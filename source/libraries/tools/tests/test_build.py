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

"""Test the standalone library build entry point."""

from __future__ import annotations

import importlib.util
import io
import json
import lzma
import os
import re
import subprocess
import sys
import tarfile
import tempfile
import threading
import tomllib
import unittest
import xml.etree.ElementTree as element_tree
from pathlib import Path
from types import ModuleType
from unittest import mock

from packaging.requirements import Requirement
from packaging.utils import canonicalize_name, parse_wheel_filename
from packaging.version import Version

BUILD_TOOL_PATH = Path(__file__).resolve().parents[1] / "build.py"
BUILD_TOOL_SPEC = importlib.util.spec_from_file_location("isaacsim_library_build_tool", BUILD_TOOL_PATH)
if BUILD_TOOL_SPEC is None or BUILD_TOOL_SPEC.loader is None:
    raise RuntimeError(f"Cannot load build tool from {BUILD_TOOL_PATH}")
build_tool = importlib.util.module_from_spec(BUILD_TOOL_SPEC)
sys.modules[BUILD_TOOL_SPEC.name] = build_tool
BUILD_TOOL_SPEC.loader.exec_module(build_tool)
sys.modules["cli_for_build_tests"] = ModuleType("cli_for_build_tests")
sys.modules["cli_for_build_tests"].__path__ = [str(BUILD_TOOL_PATH.parents[3] / "source/cli")]
previous_bytecode_setting, sys.dont_write_bytecode = sys.dont_write_bytecode, True
try:
    from cli_for_build_tests.core import build as example_build
    from cli_for_build_tests.core import models
finally:
    sys.dont_write_bytecode = previous_bytecode_setting


class BuildMetricsTests(unittest.TestCase):
    """Test source build storage measurements."""

    @unittest.skipIf(os.name == "nt", "Symlink identity test requires Unix filesystem semantics")
    def test_directory_storage_counts_unique_regular_files(self) -> None:
        """Exclude symlinks and count hard-linked content once."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            original = root / "original.bin"
            original.write_bytes(b"x" * 100)
            os.link(original, root / "hard-link.bin")
            (root / "symbolic-link.bin").symlink_to(original)

            metrics = build_tool._directory_storage(root)

        self.assertEqual(metrics["logical_size_bytes"], 100)
        self.assertGreaterEqual(metrics["disk_size_bytes"], 100)
        self.assertEqual(metrics["file_count"], 1)


class HostPlatformTests(unittest.TestCase):
    """Test supported host and Packman platform selection."""

    def test_detect_host_platform_supported_hosts(self) -> None:
        """Map every supported host to the expected Packman platform."""
        cases = (
            ("win32", "AMD64", "windows-x86_64", "windows-x86_64", ".exe"),
            ("linux", "x86_64", "linux-x86_64", "manylinux_2_35_x86_64", ""),
            ("linux", "aarch64", "linux-aarch64", "manylinux_2_35_aarch64", ""),
        )
        for system, machine, name, packman_platform, executable_suffix in cases:
            with self.subTest(system=system, machine=machine):
                with mock.patch.object(build_tool.sys, "platform", system):
                    with mock.patch.object(build_tool.platform, "machine", return_value=machine):
                        host = build_tool._detect_host_platform()
                self.assertEqual(host.name, name)
                self.assertEqual(host.packman_platform, packman_platform)
                self.assertEqual(host.executable_suffix, executable_suffix)

    def test_detect_host_platform_rejects_unsupported_host(self) -> None:
        """Reject an operating system outside the build contract."""
        with mock.patch.object(build_tool.sys, "platform", "darwin"):
            with mock.patch.object(build_tool.platform, "machine", return_value="arm64"):
                with self.assertRaisesRegex(RuntimeError, "Unsupported library build host"):
                    build_tool._detect_host_platform()


class WindowsCompilerEnvironmentTests(unittest.TestCase):
    """Test deterministic MSVC selection on Windows build hosts."""

    def test_existing_msvc_compiler_avoids_environment_setup(self) -> None:
        """Reuse an already initialized Visual Studio developer environment."""
        compiler = Path(r"C:\VS\bin\cl.exe")
        with (
            mock.patch.object(build_tool.sys, "platform", "win32"),
            mock.patch.object(build_tool, "WINDOWS_TOOLCHAIN_DIRECTORY", Path(r"Z:\missing-host-dependencies")),
            mock.patch.dict(build_tool.os.environ, {"INCLUDE": "include", "LIB": "lib"}, clear=False),
            mock.patch.object(build_tool.shutil, "which", return_value=str(compiler)),
            mock.patch.object(build_tool.subprocess, "run") as run,
        ):
            selected = build_tool.ensure_windows_msvc_environment()

        self.assertEqual(selected, compiler.resolve())
        run.assert_not_called()

    def test_packaged_msvc_precedes_ambient_compiler(self) -> None:
        """Accept the pinned compiler when optional setup makes its activation return nonzero."""
        installation = Path("repo").absolute() / "_build" / "host-deps" / "msvc"
        vsdevcmd = installation / "Common7" / "Tools" / "VsDevCmd.bat"
        ambient_compiler = Path(r"C:\Visual Studio\VC\Tools\MSVC\bin\HostX64\x64\cl.exe")
        compiler = installation / "VC" / "Tools" / "MSVC" / "bin" / "HostX64" / "x64" / "cl.exe"
        cache_installation = Path("producer-cache").absolute() / "+c1"
        cache_compiler = cache_installation / compiler.relative_to(installation)
        compiler_path = "C:\\\u5de5\u5177\u2028\U0001f6e0\\bin"
        completed = subprocess.CompletedProcess(
            [],
            255,
            stdout=f"Path={compiler_path}\r\nInclude=msvc-include\r\nLib=msvc-lib\r\n".encode("utf-16-le"),
            stderr=b"optional setup warning\x9d",
        )

        with (
            mock.patch.object(build_tool.sys, "platform", "win32"),
            mock.patch.object(build_tool, "WINDOWS_TOOLCHAIN_DIRECTORY", installation.parent),
            mock.patch.dict(
                build_tool.os.environ,
                {"VSINSTALLDIR": r"C:\Program Files\Microsoft Visual Studio\2022\Enterprise"},
                clear=False,
            ),
            mock.patch.object(build_tool.Path, "is_file", return_value=True),
            mock.patch.object(build_tool, "_has_packaged_windows_sdk", return_value=True),
            mock.patch.object(
                build_tool.Path,
                "resolve",
                autospec=True,
                side_effect=lambda path: {installation: cache_installation}.get(path, path),
            ),
            mock.patch.object(
                build_tool.shutil,
                "which",
                side_effect=(str(ambient_compiler), str(cache_compiler)),
            ) as which,
            mock.patch.object(build_tool.subprocess, "run", return_value=completed) as run,
            mock.patch.object(build_tool.locale, "getpreferredencoding", return_value="cp1252"),
            mock.patch.object(build_tool, "_activate_packaged_windows_sdk") as activate_sdk,
            mock.patch.object(build_tool, "activate_packaged_windows_debug_runtime") as activate_debug_runtime,
            mock.patch.object(build_tool._WINDOWS_DIAGNOSTICS, "log_windows_diagnostics") as diagnostics,
        ):
            selected = build_tool.ensure_windows_msvc_environment(require_debug_runtime=True)
            activated_path = build_tool._windows_environment_value(build_tool.os.environ, "PATH")

        self.assertEqual(selected, compiler)
        self.assertEqual(
            [call.args[1] for call in diagnostics.call_args_list],
            ["msvc-discovery", "msvc-activation", "msvc-selected"],
        )
        self.assertEqual(diagnostics.call_args_list[1].kwargs["context"]["script"], str(vsdevcmd))
        self.assertEqual(diagnostics.call_args_list[1].kwargs["context"]["returncode"], 255)
        self.assertEqual(diagnostics.call_args_list[1].kwargs["context"]["stderr"], "optional setup warning\ufffd")
        self.assertEqual(diagnostics.call_args.kwargs["context"]["compiler"], str(compiler))
        self.assertEqual(len(run.call_args_list), 1)
        environment_command = run.call_args.args[0]
        self.assertIn(str(vsdevcmd), environment_command)
        self.assertTrue(environment_command.startswith("cmd.exe /d /u /c "))
        self.assertIn(" >nul & set", environment_command)
        self.assertFalse(any(name.casefold() == "vsinstalldir" for name in run.call_args.kwargs["env"]))
        self.assertFalse(run.call_args.kwargs["check"])
        self.assertFalse(run.call_args.kwargs.get("text", False))
        self.assertEqual(activated_path, compiler_path)
        activate_sdk.assert_called_once_with(installation.parent / "winsdk")
        activate_debug_runtime.assert_called_once_with(installation, installation.parent / "winsdk")
        self.assertEqual(which.call_args_list, [mock.call("cl.exe"), mock.call("cl.exe", path=compiler_path)])

    def test_packaged_msvc_failure_preserves_and_reuses_ambient_environment(self) -> None:
        """Fall back to Rattler's active compiler without leaking partial packaged activation state."""
        installation = Path("repo") / "_build" / "host-deps" / "msvc"
        ambient_compiler = Path(r"C:\Visual Studio\VC\Tools\MSVC\bin\HostX64\x64\cl.exe")
        completed = subprocess.CompletedProcess(
            [],
            255,
            stdout="Path=partial-packaged-path\r\nINCLUDE=partial-packaged-include\r\n".encode("utf-16-le"),
            stderr=b"",
        )

        with (
            mock.patch.object(build_tool.sys, "platform", "win32"),
            mock.patch.object(build_tool, "WINDOWS_TOOLCHAIN_DIRECTORY", installation.parent),
            mock.patch.dict(
                build_tool.os.environ,
                {"PATH": "ambient-path", "INCLUDE": "ambient-include", "LIB": "ambient-lib"},
                clear=False,
            ),
            mock.patch.object(build_tool.Path, "is_file", return_value=True),
            mock.patch.object(build_tool, "_has_packaged_windows_sdk", return_value=True),
            mock.patch.object(
                build_tool.shutil,
                "which",
                side_effect=(str(ambient_compiler), str(installation / "VC" / "bin" / "cl.exe")),
            ),
            mock.patch.object(build_tool.subprocess, "run", return_value=completed),
            mock.patch.object(build_tool, "_activate_packaged_windows_sdk") as activate_sdk,
        ):
            selected = build_tool.ensure_windows_msvc_environment()

            self.assertEqual(build_tool.os.environ["PATH"], "ambient-path")
            self.assertEqual(build_tool.os.environ["INCLUDE"], "ambient-include")

        self.assertEqual(selected, ambient_compiler.resolve())
        activate_sdk.assert_not_called()

    def test_packaged_msvc_failure_reports_exit_code_without_fallback(self) -> None:
        """Report the activation status when neither the pinned nor ambient compiler is usable."""
        installation = Path("repo") / "_build" / "host-deps" / "msvc"
        mixed_diagnostics = "activation failed".encode("utf-16-le") + b"optional warning"
        completed = subprocess.CompletedProcess(
            [], 255, stdout="Path=broken-path\r\n".encode("utf-16-le"), stderr=mixed_diagnostics
        )

        with (
            mock.patch.object(build_tool.sys, "platform", "win32"),
            mock.patch.object(build_tool, "WINDOWS_TOOLCHAIN_DIRECTORY", installation.parent),
            mock.patch.dict(build_tool.os.environ, {"INCLUDE": "", "LIB": ""}, clear=False),
            mock.patch.object(build_tool.Path, "is_file", return_value=True),
            mock.patch.object(build_tool, "_has_packaged_windows_sdk", return_value=True),
            mock.patch.object(
                build_tool.shutil,
                "which",
                side_effect=(str(installation / "ambient" / "cl.exe"), None),
            ),
            mock.patch.object(build_tool.subprocess, "run", return_value=completed),
            mock.patch.object(build_tool._WINDOWS_DIAGNOSTICS, "log_windows_diagnostics") as diagnostics,
        ):
            with self.assertRaisesRegex(RuntimeError, "initialization exit code: 255"):
                build_tool.ensure_windows_msvc_environment()

        self.assertEqual(diagnostics.call_args.args[1], "msvc-unusable")
        self.assertEqual(
            diagnostics.call_args.kwargs["context"]["stderr"],
            f"<{len(mixed_diagnostics)} bytes of non-text diagnostics>",
        )

    def test_packaged_windows_debug_runtimes_are_exposed_to_stub_generation(self) -> None:
        """Make the portable Debug CRT and UCRT discoverable during isolated imports."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            toolchain_root = Path(temporary_directory) / "msvc"
            sdk_root = Path(temporary_directory) / "winsdk"
            debug_runtime = (
                toolchain_root
                / "VC"
                / "Redist"
                / "MSVC"
                / "14.44.35207"
                / "debug_nonredist"
                / "x64"
                / "Microsoft.VC143.DebugCRT"
            )
            debug_runtime.mkdir(parents=True)
            debug_ucrt = sdk_root / "bin" / "x64" / "ucrt"
            debug_ucrt.mkdir(parents=True)
            (debug_ucrt / "ucrtbased.dll").touch()
            with mock.patch.dict(build_tool.os.environ, {"PATH": "runner-path"}, clear=False):
                build_tool.activate_packaged_windows_debug_runtime(toolchain_root, sdk_root)

                self.assertEqual(build_tool.os.environ["PATH"], f"{debug_runtime};{debug_ucrt};runner-path")
                self.assertEqual(
                    build_tool.os.environ[build_tool.WINDOWS_DEBUG_RUNTIME_PATH_VARIABLE],
                    os.pathsep.join((str(debug_runtime), str(debug_ucrt))),
                )

    def test_packaged_windows_sdk_adds_x64_include_library_and_tool_paths(self) -> None:
        """Compose the flat Packman SDK layout with the initialized MSVC environment."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            sdk_root = Path(temporary_directory) / "winsdk"
            include_paths = tuple(sdk_root / "include" / name for name in ("ucrt", "um", "shared"))
            library_paths = tuple(sdk_root / "lib" / name / "x64" for name in ("ucrt", "um"))
            binary_path = sdk_root / "bin" / "x64"
            for path in (*include_paths, *library_paths, binary_path):
                path.mkdir(parents=True, exist_ok=True)
            (library_paths[1] / "kernel32.lib").touch()
            for executable in ("rc.exe", "mt.exe"):
                (binary_path / executable).touch()

            with mock.patch.dict(
                build_tool.os.environ,
                {"PATH": "runner-path", "INCLUDE": "msvc-include", "LIB": "msvc-lib"},
                clear=False,
            ):
                build_tool._activate_packaged_windows_sdk(sdk_root)

                self.assertEqual(build_tool.os.environ["PATH"], f"{binary_path};runner-path")
                self.assertEqual(
                    build_tool.os.environ["INCLUDE"],
                    ";".join((*map(str, include_paths), "msvc-include")),
                )
                self.assertEqual(
                    build_tool.os.environ["LIB"],
                    ";".join((*map(str, library_paths), "msvc-lib")),
                )
                self.assertEqual(build_tool.os.environ["WindowsSdkDir"], f"{sdk_root}\\")

    def test_vswhere_environment_provides_x64_msvc(self) -> None:
        """Import VsDevCmd output when CI exposes LLVM but not cl.exe on PATH."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            toolchain_directory = root / "host-deps"
            packaged_vsdevcmd = toolchain_directory / "msvc" / "Common7" / "Tools" / "VsDevCmd.bat"
            packaged_vsdevcmd.parent.mkdir(parents=True)
            packaged_vsdevcmd.touch()
            (toolchain_directory / "winsdk" / "x64" / "ucrt").mkdir(parents=True)
            vswhere = root / "Microsoft Visual Studio" / "Installer" / "vswhere.exe"
            vswhere.parent.mkdir(parents=True)
            vswhere.touch()
            installation = root / "Visual Studio" / "2022" / "Professional"
            vsdevcmd = installation / "Common7" / "Tools" / "VsDevCmd.bat"
            vsdevcmd.parent.mkdir(parents=True)
            vsdevcmd.touch()
            compiler = installation / "VC" / "Tools" / "MSVC" / "bin" / "HostX64" / "x64" / "cl.exe"

            completed = (
                subprocess.CompletedProcess([], 0, stdout=f"{installation}\n", stderr=""),
                subprocess.CompletedProcess(
                    [], 0, stdout="PATH=msvc-path\r\nINCLUDE=msvc-include\r\n".encode("utf-16-le"), stderr=b""
                ),
            )
            with (
                mock.patch.object(build_tool.sys, "platform", "win32"),
                mock.patch.object(build_tool, "WINDOWS_TOOLCHAIN_DIRECTORY", toolchain_directory),
                mock.patch.dict(build_tool.os.environ, {"ProgramFiles(x86)": str(root)}, clear=False),
                mock.patch.object(build_tool.shutil, "which", side_effect=(None, str(compiler))),
                mock.patch.object(build_tool.subprocess, "run", side_effect=completed) as run,
                mock.patch.object(build_tool, "_activate_packaged_windows_sdk") as activate_sdk,
            ):
                selected = build_tool.ensure_windows_msvc_environment()

                self.assertEqual(build_tool.os.environ["PATH"], "msvc-path")
                self.assertEqual(build_tool.os.environ["INCLUDE"], "msvc-include")
                activate_sdk.assert_not_called()

        self.assertEqual(selected, compiler.resolve())
        vswhere_command = run.call_args_list[0].args[0]
        self.assertIn("[17.0,18.0)", vswhere_command)
        environment_command = run.call_args_list[1].args[0]
        self.assertIsInstance(environment_command, str)
        self.assertIn(str(vsdevcmd), environment_command)
        self.assertNotIn(" /s ", environment_command)
        self.assertFalse(run.call_args_list[1].kwargs["check"])

    def test_configure_forces_resolved_msvc_compiler(self) -> None:
        """Prevent an earlier clang.exe entry on PATH from winning CMake detection."""
        compiler = Path(r"C:\VS\bin\cl.exe")
        with mock.patch.object(build_tool, "_run") as run:
            build_tool._configure(
                Path(r"C:\cmake.exe"),
                Path(r"C:\ninja.exe"),
                None,
                Path(r"C:\build"),
                "Release",
                build_tool._BUILD_PROFILES["cpp-library"],
                Path(r"C:\native-runtime"),
                None,
                None,
                None,
                Path(r"C:\pixi-build"),
                Path(r"C:\licenses\PIP-LICENSES.txt"),
                msvc_compiler=compiler,
            )

        command = run.call_args.args[0]
        self.assertIn("-DCMAKE_EXPORT_COMPILE_COMMANDS=ON", command)
        self.assertIn(f"-DCMAKE_C_COMPILER={compiler}", command)
        self.assertIn(f"-DCMAKE_CXX_COMPILER={compiler}", command)
        self.assertIn(r"-DISAACSIM_PUBLIC_DEPS_ROOT=C:\pixi-build", command)
        self.assertIn(r"-DISAACSIM_NATIVE_RUNTIME_DEPS_DIR=C:\native-runtime", command)
        self.assertIn(r"-DISAACSIM_COLLECTED_PYTHON_LICENSE_FILE=C:\licenses\PIP-LICENSES.txt", command)


class LinuxCompilerTests(unittest.TestCase):
    """Keep native and CUDA compilation on the provisioned Linux toolchain."""

    def test_configure_selects_pixi_compilers_over_ambient_environment(self) -> None:
        """Ignore a caller's compiler selection for C, C++, and CUDA host builds."""
        with (
            mock.patch.dict(build_tool.os.environ, {"CC": "/usr/bin/cc", "CXX": "/usr/bin/c++"}),
            mock.patch.object(build_tool.sys, "platform", "linux"),
            mock.patch.object(build_tool.platform, "machine", return_value="x86_64"),
            mock.patch.object(build_tool, "_run") as run,
        ):
            build_tool._configure(
                Path("/cmake"),
                Path("/ninja"),
                None,
                Path("/build"),
                "Release",
                build_tool._BUILD_PROFILES["cpp-library"],
                Path("/runtime"),
                None,
                None,
                None,
                Path("/pixi"),
                Path("/licenses"),
            )
        command = run.call_args.args[0]
        gcc = Path("/pixi/bin/x86_64-conda-linux-gnu-gcc")
        gxx = Path("/pixi/bin/x86_64-conda-linux-gnu-g++")
        self.assertIn(f"-DCMAKE_C_COMPILER={gcc}", command)
        self.assertIn(f"-DCMAKE_CXX_COMPILER={gxx}", command)
        self.assertIn(f"-DCMAKE_CUDA_HOST_COMPILER={gxx}", command)

    def test_changed_linux_toolchain_invalidates_configure_context(self) -> None:
        """Do not reuse discovery results from a different compiler prefix."""
        with mock.patch.object(build_tool.sys, "platform", "linux"):
            old = build_tool._configure_context({"ISAACSIM_PIXI_BUILD_PREFIX": "/old"})
            new = build_tool._configure_context({"ISAACSIM_PIXI_BUILD_PREFIX": "/new"})
        with tempfile.TemporaryDirectory() as temporary_directory:
            build_dir = Path(temporary_directory)
            (build_dir / "CMakeCache.txt").touch()
            build_tool._write_json_atomically(build_dir / build_tool.CONFIGURE_CONTEXT_FILE, old)
            self.assertIsNotNone(build_tool._configuration_refresh_reason(build_dir, new))

    def test_changed_lock_refreshes_compiler_at_same_prefix(self) -> None:
        """Refresh compiler discovery after an in-place locked toolchain update."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            lock = root / "pixi.lock"
            environment = {"ISAACSIM_PIXI_BUILD_PREFIX": "/pixi"}
            with (
                mock.patch.object(build_tool, "REPOSITORY_ROOT", root),
                mock.patch.object(build_tool.sys, "platform", "linux"),
            ):
                lock.write_text("old toolchain", encoding="utf-8")
                old = build_tool._configure_context(environment)
                (root / "CMakeCache.txt").touch()
                build_tool._write_json_atomically(root / build_tool.CONFIGURE_CONTEXT_FILE, old)
                self.assertIsNone(build_tool._configuration_refresh_reason(root, old))
                lock.write_text("updated toolchain", encoding="utf-8")
                new = build_tool._configure_context(environment)
            self.assertIsNotNone(build_tool._configuration_refresh_reason(root, new))


class SubprocessEnvironmentTests(unittest.TestCase):
    """Test environment isolation between Pixi and Packman subprocesses."""

    def test_run_can_remove_inherited_environment_variable(self) -> None:
        """Remove a Pixi loader path before launching a tool with its own runtime."""
        with (
            mock.patch.dict(build_tool.os.environ, {"LD_LIBRARY_PATH": "/pixi/lib"}, clear=False),
            mock.patch.object(build_tool.subprocess, "run") as run,
        ):
            build_tool._run(["command"], environment={"LD_LIBRARY_PATH": None})

        environment = run.call_args.kwargs["env"]
        self.assertNotIn("LD_LIBRARY_PATH", environment)

    def test_packman_pull_removes_pixi_loader_path(self) -> None:
        """Keep Packman's bundled Python independent from the Pixi Python runtime."""
        host = build_tool._HostPlatform("linux-x86_64", "manylinux_2_35_x86_64", "")
        with mock.patch.object(build_tool, "_run") as run:
            build_tool._pull_dependencies(host)

        self.assertEqual(run.call_args.kwargs["environment"], {"LD_LIBRARY_PATH": None})


class BuildDirectoryTests(unittest.TestCase):
    """Test stable build-tree naming used by packaging commands."""

    def test_get_build_directory_preserves_release_profile_contract(self) -> None:
        """Use established directory names for standard and native release builds."""
        self.assertEqual(
            build_tool._get_build_directory("standard", "Release").name,
            "isaacsim-libraries-release",
        )
        self.assertEqual(
            build_tool._get_build_directory("cpp-library", "Release").name,
            "isaacsim-libraries-cpp-library",
        )
        self.assertEqual(
            build_tool._get_build_directory("cpp-library", "Debug").name,
            "isaacsim-libraries-cpp-library-debug",
        )
        self.assertEqual(
            build_tool._get_build_directory("standard", "Release", "minimum").name,
            "isaacsim-libraries-release-minimum",
        )


class ConfigureTests(unittest.TestCase):
    """Test CMake configuration arguments."""

    def test_configure_enables_native_coverage(self) -> None:
        """Forward coverage selection to the CMake library build."""
        with mock.patch.object(build_tool, "_run") as run:
            build_tool._configure(
                Path("/cmake"),
                Path("/ninja"),
                Path("/python"),
                Path("/build"),
                "Release",
                build_tool._BuildProfile(False, True, True),
                Path("/native-runtime"),
                None,
                None,
                None,
                Path("/pixi-build"),
                Path("/licenses/PIP-LICENSES.txt"),
                coverage_enabled=True,
            )

        self.assertIn("-DISAACSIM_ENABLE_COVERAGE=ON", run.call_args.args[0])
        self.assertIn(f"-DISAACSIM_PUBLIC_DEPS_ROOT={Path('/pixi-build')}", run.call_args.args[0])
        self.assertIn(f"-DISAACSIM_NATIVE_RUNTIME_DEPS_DIR={Path('/native-runtime')}", run.call_args.args[0])
        self.assertIn(
            f"-DISAACSIM_COLLECTED_PYTHON_LICENSE_FILE={Path('/licenses/PIP-LICENSES.txt')}",
            run.call_args.args[0],
        )

    def test_configure_can_discard_stale_cache(self) -> None:
        """Request CMake's targeted cache reset without deleting build outputs."""
        with mock.patch.object(build_tool, "_run") as run:
            build_tool._configure(
                Path("/cmake"),
                Path("/ninja"),
                None,
                Path("/build"),
                "Release",
                build_tool._BUILD_PROFILES["cpp-library"],
                Path("/native-runtime"),
                None,
                None,
                None,
                Path("/pixi-build"),
                Path("/licenses/PIP-LICENSES.txt"),
                fresh=True,
            )

        self.assertEqual(run.call_args.args[0][:2], [Path("/cmake"), "--fresh"])


class ConfigureContextTests(unittest.TestCase):
    """Test safe reuse of CMake caches across build environments."""

    def test_context_distinguishes_linbuild_from_host(self) -> None:
        """Do not share system-library results between the host and linbuild."""
        host = build_tool._configure_context({})
        linbuild = build_tool._configure_context({"LINBUILD_EMBEDDED": "1"})

        self.assertEqual(host["execution_environment"], "host")
        self.assertEqual(linbuild["execution_environment"], "linbuild")

    def test_existing_unrecorded_cache_is_refreshed(self) -> None:
        """Safely migrate build trees created before context tracking."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            build_directory = Path(temporary_directory)
            (build_directory / "CMakeCache.txt").touch()

            reason = build_tool._configuration_refresh_reason(build_directory, build_tool._configure_context({}))

        self.assertIn("not recorded", reason or "")

    def test_missing_cached_file_is_refreshed(self) -> None:
        """Recover when a cached host dependency is absent in the active environment."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            build_directory = Path(temporary_directory)
            context = build_tool._configure_context({})
            build_tool._write_json_atomically(build_directory / build_tool.CONFIGURE_CONTEXT_FILE, context)
            missing = build_directory / "missing.so"
            (build_directory / "CMakeCache.txt").write_text(
                f"GL_DISPATCH:FILEPATH={missing}\nIGNORED:FILEPATH=IGNORED-NOTFOUND\n",
                encoding="utf-8",
            )

            reason = build_tool._configuration_refresh_reason(build_directory, context)

        self.assertIn(str(missing), reason or "")


class PixiManifestTests(unittest.TestCase):
    """Test the standalone library dependency ownership contract."""

    def test_pixi_license_file_must_be_nonempty(self) -> None:
        """Reject a missing or empty launcher-selected compliance aggregate."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            license_file = Path(temporary_directory) / "PIP-LICENSES.txt"
            with mock.patch.dict(
                build_tool.os.environ,
                {build_tool.PIXI_LICENSE_FILE_VARIABLE: str(license_file)},
                clear=False,
            ):
                with self.assertRaisesRegex(RuntimeError, "missing or empty"):
                    build_tool._read_pixi_license_file()
                license_file.write_text("dependency notice\n", encoding="utf-8")
                self.assertEqual(build_tool._read_pixi_license_file(), license_file.resolve())

    def test_pixi_owns_public_build_tools_and_python(self) -> None:
        """Keep migrated tools exact and out of the Packman graph."""
        with (build_tool.REPOSITORY_ROOT / "pixi.toml").open("rb") as stream:
            pixi = tomllib.load(stream)

        build_tools = pixi["feature"]["build-tools"]
        dependency_groups = {
            "python": pixi["feature"]["python"]["dependencies"],
            "build-tools": build_tools["dependencies"],
        }
        workspace_platforms = {
            platform if isinstance(platform, str) else platform["name"] for platform in pixi["workspace"]["platforms"]
        }
        self.assertLessEqual(set(build_tools["target"]), workspace_platforms)
        for platform, configuration in build_tools["target"].items():
            self.assertNotIn("pypi-dependencies", configuration)
            dependency_groups[f"build-tools.target.{platform}"] = configuration["dependencies"]

        # Conda pip pulls in wheel, whose packaging requirement conflicts with the OvPhysX overlay.
        for group_name, dependencies in dependency_groups.items():
            self.assertNotIn("pip", dependencies, group_name)
            self.assertNotIn("wheel", dependencies, group_name)
        standalone = build_tools["pypi-dependencies"]
        self.assertEqual(set(standalone), {"pip"})
        self.assertRegex(standalone["pip"], r"^==[0-9]+(?:\.[0-9]+)+$")
        dependency_groups["build-tools.pypi"] = standalone

        pixi_owned_dependencies = set()
        for group_name, dependencies in dependency_groups.items():
            for name, requirement in dependencies.items():
                with self.subTest(group=group_name, dependency=name):
                    pixi_owned_dependencies.add(name.replace("_", "-"))
                    if isinstance(requirement, str):
                        self.assertRegex(requirement, r"^==[^=].+", "dependency must use an exact version pin")
                    else:
                        self.assertEqual(set(requirement), {"path"})
                        recipe_path = build_tool.REPOSITORY_ROOT / requirement["path"]
                        if recipe_path.is_dir():
                            recipe_path /= "recipe.yaml"
                        self.assertTrue(recipe_path.is_file(), f"local recipe does not exist: {recipe_path}")

        self.assertNotIn("solve-group", pixi["environments"]["build-driver"])
        packman = element_tree.parse(build_tool.DEPENDENCY_MANIFEST).getroot()
        for name in sorted(pixi_owned_dependencies):
            self.assertIsNone(packman.find(f"./dependency[@name='{name}']"))

    def test_source_recipes_are_checksum_pinned_and_limited_to_approved_packages(self) -> None:
        """Use source recipes only for reviewed portability or availability exceptions."""
        lock = (build_tool.REPOSITORY_ROOT / "pixi.lock").read_text(encoding="utf-8")
        self.assertIn("conda_source: cumotion", lock)
        self.assertIn("conda_source: ovphysx-sdk", lock)
        self.assertIn("conda_source: stb", lock)
        self.assertIn("conda_source: electron", lock)
        self.assertIn("conda_source: libzlib", lock)
        self.assertIn("conda_source: zlib", lock)
        self.assertNotIn("conda_source: sdl3", lock)
        for platform in ("linux-64", "linux-aarch64", "win-64"):
            self.assertIn(f"conda-forge/{platform}/sdl3-3.4.14-", lock)
        self.assertNotIn("conda_source: doctest", lock.split("win-64:", maxsplit=1)[1].split("default:", maxsplit=1)[0])
        recipe_directory = build_tool.REPOSITORY_ROOT / "deps" / "recipes"
        self.assertEqual(
            sorted(
                path.relative_to(recipe_directory).as_posix() for path in recipe_directory.rglob("*") if path.is_file()
            ),
            [
                "cumotion/install.py",
                "cumotion/recipe.yaml",
                "doctest/recipe.yaml",
                "electron/install.py",
                "electron/recipe.yaml",
                "libdatachannel/build.py",
                "libdatachannel/pixi.toml",
                "libdatachannel/recipe.yaml",
                "libvpx/build.py",
                "libvpx/recipe.yaml",
                "ltc-tables/install.py",
                "ltc-tables/recipe.yaml",
                "mdl-sdk/install.py",
                "mdl-sdk/recipe.yaml",
                "meshoptimizer-clusterlod/install.py",
                "meshoptimizer-clusterlod/recipe.yaml",
                "murmurhash3/install.py",
                "murmurhash3/recipe.yaml",
                "openssl/build.sh",
                "openssl/build_windows.py",
                "openssl/libcrypto.pc",
                "openssl/libssl.pc",
                "openssl/openssl.pc",
                "openssl/recipe.yaml",
                "ovphysx-sdk/install.py",
                "ovphysx-sdk/recipe.yaml",
                "stb/install.py",
                "stb/recipe.yaml",
                "tinyexr/install.py",
                "tinyexr/recipe.yaml",
                "zlib/build.py",
                "zlib/build.sh",
                "zlib/recipe.yaml",
                "zlib/windows-conda-abi.patch",
            ],
        )
        # the Vulkan renderer's headers, data and MDL SDK release, which conda-forge does not package.
        for package in ("ltc-tables", "mdl-sdk", "meshoptimizer-clusterlod", "murmurhash3", "tinyexr"):
            self.assertIn(f"conda_source: {package}", lock)
        mdl_recipe = (recipe_directory / "mdl-sdk" / "recipe.yaml").read_text(encoding="utf-8")
        self.assertEqual(len(re.findall(r"sha256: [0-9a-f]{64}", mdl_recipe)), 3)
        for platform in ("linux-x86-64", "linux-aarch64", "nt-x86-64"):
            self.assertIn(f"-{platform}.", mdl_recipe)
        for package, digest in (
            ("ltc-tables", "4c18b3a70ce42f23739ec5fb50e113725e8c0f9453923e70409e8315c0ac620c"),
            ("meshoptimizer-clusterlod", "e753b45fbc410031bd69cb278180ae31fa0d5430d0c3e662e3a3b100467ce0b3"),
            ("tinyexr", "01edf1e18e32e5503fdd2a35d62bb593109daa392324cec0157b150e5fd68077"),
            ("murmurhash3", "9b0800207dcc5cf631a098de0c2c30385235075adb91a211fb6156f353c345fb"),
            ("zlib", "02dd159783677a749c04adbdd02b55b8a2bcc7e054f51b76b549199a916ad584"),
        ):
            self.assertIn(f"sha256: {digest}", (recipe_directory / package / "recipe.yaml").read_text(encoding="utf-8"))
        self.assertIn("conda_source: openssl", lock)
        openssl_recipe = (recipe_directory / "openssl" / "recipe.yaml").read_text(encoding="utf-8")
        self.assertIn(
            "https://github.com/openssl/openssl/releases/download/openssl-3.5.10/openssl-3.5.10.tar.gz", openssl_recipe
        )
        self.assertIn("sha256: 809c73022dfbda5dc7c6c6908cb838d59cbbace61c02f4e6b5cbf0b3c456ca03", openssl_recipe)
        electron_recipe = (recipe_directory / "electron" / "recipe.yaml").read_text(encoding="utf-8")
        self.assertEqual(electron_recipe.count("sha256:"), 3)
        self.assertIn("https://github.com/electron/electron/releases/download/v${{ version }}/", electron_recipe)
        for digest in (
            "0b4cf0c40d985d7205a3734103ba708b57a6c6321e7f9e15ce3ce326c8c864e6",
            "3a498b5741b995eb4a239582ee49bca743082cf1d13f6f9c26bca3ad8fa6d14a",
            "602901288523b60f5a2677dcff2f540d73b0d2972fa6e8a23d6ce8a3de22b1f1",
        ):
            self.assertIn(f"sha256: {digest}", electron_recipe)
        doctest_recipe = (recipe_directory / "doctest" / "recipe.yaml").read_text(encoding="utf-8")
        self.assertIn("https://github.com/doctest/doctest/archive/refs/tags/v${{ version }}.zip", doctest_recipe)
        self.assertIn("5ddeafa34bece65b9f2e5207186fa70cd8ca44c00f41ae2c25e6e50b427c2b79", doctest_recipe)
        ovphysx_recipe = (recipe_directory / "ovphysx-sdk" / "recipe.yaml").read_text(encoding="utf-8")
        self.assertEqual(len(re.findall(r"sha256: [0-9a-f]{64}", ovphysx_recipe)), 3)
        for platform in ("linux-x86_64", "linux-aarch64", "windows-x86_64"):
            self.assertIn(f"/ovphysx-{platform}-${{{{ version }}}}", ovphysx_recipe)
        pixi = tomllib.loads((build_tool.REPOSITORY_ROOT / "pixi.toml").read_text())
        wheel_version = pixi["feature"]["runtime"]["pypi-dependencies"]["ovphysx"]["version"].removeprefix("==")
        self.assertIn(f'version: "{wheel_version}"', ovphysx_recipe)
        stb_recipe = (recipe_directory / "stb" / "recipe.yaml").read_text(encoding="utf-8")
        self.assertIn("2c980bb59875b0d32144a71867fbdebb2f77cd20.tar.gz", stb_recipe)
        self.assertIn("9a955b1b49a4410088a2e0ee2a9c057c3c907d0c1d75454144cb980aca0ba515", stb_recipe)
        datachannel_recipe = (recipe_directory / "libdatachannel" / "recipe.yaml").read_text(encoding="utf-8")
        self.assertEqual(datachannel_recipe.count("sha256:"), 3)
        self.assertIn("9e6a13abbb6846c003d817d0387b6706466e2b03.tar.gz", datachannel_recipe)
        self.assertIn("3bf5a6bdc605277c2b1f185429e86660b895fa09da21ce6db923beca964c2222", datachannel_recipe)
        for dependency in ("openssl ==3.5.10", "libsrtp2 ==2.8.1", "plog ==1.1.10", "nlohmann_json ==3.12.0"):
            with self.subTest(dependency=dependency):
                self.assertIn(dependency, datachannel_recipe)
        datachannel_build = (recipe_directory / "libdatachannel" / "build.py").read_text(encoding="utf-8")
        for dependency in ("SRTP", "PLOG", "JSON"):
            with self.subTest(dependency=dependency):
                self.assertIn(f"-DUSE_SYSTEM_{dependency}=ON", datachannel_build)

    def test_shared_schema_dependencies_are_not_duplicated(self) -> None:
        """Share overlapping Python package pins between native and Python runtimes."""
        with (build_tool.REPOSITORY_ROOT / "pixi.toml").open("rb") as stream:
            pixi = tomllib.load(stream)

        shared = pixi["feature"]["schema-runtime"]["pypi-dependencies"]
        self.assertEqual(set(shared), {"ovstage", "physx-usd-schemas"})
        self.assertTrue(shared["ovstage"]["version"].startswith("=="))
        self.assertEqual(shared["physx-usd-schemas"], "==25.11.1")
        for feature_name in ("runtime", "native-runtime", "minimum-runtime"):
            dependencies = pixi["feature"][feature_name]["pypi-dependencies"]
            self.assertTrue(shared.keys().isdisjoint(dependencies))

    def test_library_newton_schema_requirements_accept_locked_version(self) -> None:
        """Keep every library distribution compatible with the locked Newton schemas."""
        with (build_tool.REPOSITORY_ROOT / "pixi.toml").open("rb") as stream:
            pixi = tomllib.load(stream)

        locked_specifier = pixi["feature"]["runtime"]["pypi-dependencies"]["newton-usd-schemas"]
        self.assertRegex(locked_specifier, r"^==[^=,]+$", "Newton schema runtime dependency must be exact")
        locked_version = Version(locked_specifier.removeprefix("=="))

        libraries = build_tool.REPOSITORY_ROOT / "source" / "libraries"
        requirements: dict[Path, Requirement] = {}
        for pyproject_path in sorted(libraries.glob("*/**/pyproject.toml")):
            with pyproject_path.open("rb") as stream:
                project = tomllib.load(stream).get("project", {})
            for dependency in project.get("dependencies", []):
                requirement = Requirement(dependency)
                if requirement.name == "newton-usd-schemas":
                    requirements[pyproject_path] = requirement

        self.assertTrue(requirements)
        for pyproject_path, requirement in requirements.items():
            with self.subTest(pyproject=pyproject_path.relative_to(libraries)):
                self.assertIn(locked_version, requirement.specifier)

    def test_library_requirements_agree_with_runtime_pins(self) -> None:
        """Keep library requirements, including extras, on the versions the runtime environment locks."""
        lock = (build_tool.REPOSITORY_ROOT / "pixi.lock").read_text(encoding="utf-8").splitlines()
        # Lock platform names map to conda subdirectories; requirement markers see the matching Python platform.
        subdirs: dict[str, str] = {}
        name = None
        for line in lock[: lock.index("environments:")]:
            if line.startswith("- name: "):
                # A platform without a subdir line is named after its subdirectory.
                name = line.removeprefix("- name: ")
                subdirs[name] = name
            elif line.startswith("  subdir: ") and name:
                subdirs[name] = line.removeprefix("  subdir: ")
        python_platforms = {
            "linux-64": {"sys_platform": "linux", "platform_system": "Linux", "platform_machine": "x86_64"},
            "linux-aarch64": {"sys_platform": "linux", "platform_system": "Linux", "platform_machine": "aarch64"},
            "win-64": {"sys_platform": "win32", "platform_system": "Windows", "platform_machine": "AMD64"},
        }

        # Every Python package the runtime environment resolves, per platform, including transitive ones.
        locked: dict[str, dict[str, Version]] = {}
        start = lock.index("  runtime:")
        platform = None
        for line in lock[start + 1 :]:
            if re.fullmatch(r"  \S.*:", line):
                break
            if match := re.fullmatch(r"      (\S+):", line):
                platform = subdirs[match.group(1)]
            elif platform and line.startswith("      - pypi: "):
                wheel = line.rsplit("/", 1)[1]
                package, version, _, _ = parse_wheel_filename(wheel)
                locked.setdefault(platform, {})[canonicalize_name(package)] = version
        self.assertEqual(set(locked), set(python_platforms))

        libraries = build_tool.REPOSITORY_ROOT / "source" / "libraries"
        exact_pins: dict[str, dict[str, Version]] = {}
        checked = set()
        for pyproject_path in sorted(libraries.glob("*/**/pyproject.toml")):
            with pyproject_path.open("rb") as stream:
                project = tomllib.load(stream).get("project", {})
            requirements = list(project.get("dependencies", []))
            for extra in project.get("optional-dependencies", {}).values():
                requirements.extend(extra)
            for dependency in requirements:
                requirement = Requirement(dependency)
                name = canonicalize_name(requirement.name)
                source = f"{pyproject_path.relative_to(libraries)}: {dependency}"
                for spec in requirement.specifier:
                    if spec.operator in ("==", "===") and "*" not in spec.version:
                        exact_pins.setdefault(name, {})[source] = Version(spec.version)
                for platform, packages in sorted(locked.items()):
                    environment = {**python_platforms[platform], "python_version": "3.12", "extra": ""}
                    if name not in packages or (requirement.marker and not requirement.marker.evaluate(environment)):
                        continue
                    checked.add(name)
                    with self.subTest(requirement=source, platform=platform):
                        self.assertTrue(
                            requirement.specifier.contains(packages[name], prereleases=True),
                            f"Pixi runtime locks {name} {packages[name]} on {platform}",
                        )

        self.assertTrue({"usd-exchange", "usd-optimize", "tinyobjloader", "ovperf-collector", "pin-pink"} <= checked)
        for name, pins in exact_pins.items():
            with self.subTest(package=name):
                self.assertEqual(len(set(pins.values())), 1, pins)

        # SimReady's extra carries the asset wheel's USD pins, so a standalone retrieval install matches them.
        def pins(pyproject: str, group: str | None = None) -> dict[str, str]:
            with (libraries / "isaacsim" / pyproject / "pyproject.toml").open("rb") as stream:
                project = tomllib.load(stream)["project"]
            entries = project["optional-dependencies"][group] if group else project["dependencies"]
            return {
                canonicalize_name(requirement.name): str(requirement.specifier)
                for requirement in map(Requirement, entries)
                if canonicalize_name(requirement.name) in {"usd-exchange", "usd-optimize"}
            }

        asset_pins = pins("asset")
        self.assertEqual(set(asset_pins), {"usd-exchange", "usd-optimize"})
        self.assertTrue(all(re.fullmatch(r"==[^=,*]+", pin) for pin in asset_pins.values()), asset_pins)
        self.assertEqual(pins("storage", "retrieve"), asset_pins)

    def test_usd_optimize_uses_public_minimum_version(self) -> None:
        """Pin the public `usd-optimize` release that SimReady's optimization tier also accepts."""
        with (build_tool.REPOSITORY_ROOT / "pixi.toml").open("rb") as stream:
            pixi = tomllib.load(stream)

        expected = {"version": "==1.4.0", "index": "https://pypi.org/simple"}
        for feature_name in ("runtime", "minimum-runtime"):
            usd_optimize = pixi["feature"][feature_name]["pypi-dependencies"]["usd-optimize"]
            self.assertEqual(usd_optimize, expected)

        asset_project = build_tool.REPOSITORY_ROOT / "source" / "libraries" / "isaacsim" / "asset" / "pyproject.toml"
        with asset_project.open("rb") as stream:
            asset_dependencies = tomllib.load(stream)["project"]["dependencies"]
        self.assertIn("usd-optimize==1.4.0", asset_dependencies)

        lock = (build_tool.REPOSITORY_ROOT / "pixi.lock").read_text(encoding="utf-8")
        usd_optimize_wheels = {
            line.strip()
            for line in lock.splitlines()
            if line.lstrip().startswith("- pypi: ") and "/usd_optimize-" in line
        }
        self.assertTrue(usd_optimize_wheels)
        for wheel in usd_optimize_wheels:
            self.assertTrue(wheel.startswith("- pypi: https://files.pythonhosted.org/"), wheel)
            self.assertIn("/usd_optimize-1.4.0-", wheel)


class MurmurHash3RecipeTests(unittest.TestCase):
    """Check the MurmurHash3 recipe's header installation."""

    SCRIPT = build_tool.REPOSITORY_ROOT / "deps" / "recipes" / "murmurhash3" / "install.py"

    def _install(self, header: str) -> tuple[subprocess.CompletedProcess[str], Path]:
        """Run the recipe script on an upstream-shaped source tree.

        Args:
            header: Upstream header text.

        Returns:
            The script result and the installed header path.
        """
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        source = root / "src"
        (source / "common" / "include").mkdir(parents=True)
        (source / "common" / "include" / "MurmurHash3.h").write_text(header, encoding="utf-8")
        for notice in ("LICENSE", "NOTICE"):
            (source / notice).write_text(notice, encoding="utf-8")
        prefix = root / "prefix"
        result = subprocess.run(
            [sys.executable, str(self.SCRIPT)],
            env={**os.environ, "SRC_DIR": str(source), "PREFIX": str(prefix)},
            capture_output=True,
            text=True,
            check=False,
        )
        include = prefix / "Library" / "include" if os.name == "nt" else prefix / "include"
        return result, include / "murmurhash3" / "MurmurHash3.h"

    def test_header_declares_fixed_width_integers_for_msvc(self) -> None:
        """Add <cstdint> once after <cstring> so the MSVC branch's uint16_t is declared."""
        result, header = self._install("#pragma once\n#include <cstring>\n#include <cstring>\nuint16_t value;\n")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(
            header.read_bytes(),
            b"#pragma once\n#include <cstring>\n"
            b"#include <cstdint> // Added by the Isaac Sim recipe: the MSVC branch uses uint16_t.\n"
            b"#include <cstring>\nuint16_t value;\n",
        )

    def test_changed_upstream_header_fails_instead_of_installing_unpatched(self) -> None:
        """Refuse an upstream header without the include the patch anchors on."""
        result, header = self._install("#pragma once\nuint16_t value;\n")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("no longer includes <cstring>", result.stderr)
        self.assertFalse(header.exists())


class DeveloperEnvironmentBuildTests(unittest.TestCase):
    """Test creation of the complete build-owned developer environment."""

    def _write_package(self, build_directory: Path, name: str) -> tuple[str, ...]:
        """Write one complete package manifest and return its components.

        Args:
            build_directory: Directory containing the CMake build.
            name: Name of the item.

        Returns:
            The resulting value.
        """
        components = tuple(f"{name}-{surface}" for surface in build_tool.DEVELOPER_ENVIRONMENT_SURFACES)
        package_directory = build_directory / "packages" / name
        package_directory.mkdir(parents=True)
        package_directory.joinpath("package.json").write_text(
            "{\n"
            f'  "name": "{name}",\n'
            '  "complete": true,\n'
            '  "components": {\n'
            f'    "runtime": "{components[0]}",\n'
            f'    "development": "{components[1]}",\n'
            f'    "python": "{components[2]}"\n'
            "  }\n"
            "}\n",
            encoding="utf-8",
        )
        return components

    def test_materialize_developer_environment_installs_every_surface_and_replaces_stale_tree(self) -> None:
        """Publish all components together and remove prior generated environments."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            build_directory = Path(temporary_directory)
            alpha = self._write_package(build_directory, "alpha")
            beta = self._write_package(build_directory, "beta")
            environment_path = build_directory / build_tool.DEVELOPER_ENVIRONMENT_DIRECTORY
            environment_path.mkdir()
            (environment_path / "stale").touch()
            legacy_path = build_directory / "examples-dev"
            legacy_path.mkdir()

            def install(
                command: list[object],
                *,
                environment: dict[str, str | None],
                quiet: bool,
            ) -> None:
                prefix = Path(command[command.index("--prefix") + 1])
                component = str(command[command.index("--component") + 1])
                (prefix / "lib" / "cmake").mkdir(parents=True, exist_ok=True)
                (prefix / "python").mkdir(exist_ok=True)
                (prefix / component).touch()
                self.assertEqual(environment, {"CMAKE_INSTALL_MODE": None, "DESTDIR": None})
                self.assertTrue(quiet)

            with mock.patch.object(build_tool, "_run", side_effect=install) as run:
                actual_components = build_tool._materialize_developer_environment(
                    Path("/cmake"), build_directory, "Release"
                )

            expected_components = (alpha[0], beta[0], alpha[1], beta[1], alpha[2], beta[2])
            self.assertEqual(actual_components, expected_components)
            self.assertEqual(run.call_count, len(expected_components))
            self.assertFalse((environment_path / "stale").exists())
            self.assertFalse(legacy_path.exists())
            for component in expected_components:
                self.assertTrue((environment_path / component).is_file())

    def test_restore_sdk_installs_only_python_and_preserves_native_layout(self) -> None:
        """Restore a real archive while retaining the existing Python installation contract."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            build_directory = root / "build"
            self._write_package(build_directory, "alpha")
            manifest_path = build_directory / "packages/alpha/package.json"
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            manifest["version"] = "1.0.0"
            manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
            archives = root / "archives"
            archives.mkdir()
            with tarfile.open(archives / "alpha-1.0.0-test-sdk.tar.xz", "w:xz") as archive:
                archive.add(manifest_path, arcname="share/isaacsim/packages/alpha/package.json")
                for name in ("lib/cmake/alpha/alphaConfig.cmake", "include/alpha.h", "lib/alpha.so.1"):
                    member = tarfile.TarInfo(name)
                    member.size = 6
                    archive.addfile(member, io.BytesIO(b"native"))
                alias = tarfile.TarInfo("lib/alpha.so")
                alias.type = tarfile.SYMTYPE
                alias.linkname = "alpha.so.1"
                archive.addfile(alias)
                hard_link = tarfile.TarInfo("lib/alpha-hard.so")
                hard_link.type = tarfile.LNKTYPE
                hard_link.linkname = "lib/alpha.so.1"
                archive.addfile(hard_link)

            def install(command: list[object], **_: object) -> None:
                self.assertEqual(command[command.index("--component") + 1], "alpha-python")
                prefix = Path(command[command.index("--prefix") + 1])
                (prefix / "python").mkdir()
                (prefix / "python/alpha.py").write_text("python", encoding="utf-8")

            with (
                mock.patch.object(build_tool.sysconfig, "get_platform", return_value="test"),
                mock.patch.object(build_tool, "_developer_environment_inputs") as fingerprint,
                mock.patch.object(build_tool, "_run", side_effect=install) as run,
            ):
                build_tool._materialize_developer_environment(
                    Path("/cmake"), build_directory, "Release", sdk_archives=archives
                )
            fingerprint.assert_not_called()
            self.assertEqual(run.call_count, 1)
            environment = build_directory / build_tool.DEVELOPER_ENVIRONMENT_DIRECTORY
            self.assertEqual((environment / "include/alpha.h").read_bytes(), b"native")
            self.assertEqual((environment / "lib/alpha.so").read_bytes(), b"native")
            self.assertEqual((environment / "lib/alpha-hard.so").read_bytes(), b"native")
            self.assertEqual((environment / "python/alpha.py").read_text(), "python")

    def test_sdk_decompression_is_bounded_before_tar_parsing(self) -> None:
        """Reject oversized decoded metadata before the tar parser can allocate it."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            archive = root / "oversized.tar.xz"
            with lzma.open(archive, "wb") as compressed:
                compressed.write(b"\0" * 4096)
            with (
                mock.patch.object(build_tool, "SDK_ARCHIVE_MAX_BYTES", 1024),
                mock.patch.object(build_tool.tarfile, "TarFile") as parse,
                self.assertRaisesRegex(RuntimeError, "decompression limit"),
            ):
                build_tool._extract_sdk_archive(archive, root / "destination")
            parse.assert_not_called()

    def test_invalid_sdk_preserves_previous_environment(self) -> None:
        """Never publish a missing, mismatched, or unsafe SDK over a working environment."""
        for failure in ("missing", "mismatch", "traversal", "link-escape", "size", "count"):
            with self.subTest(failure=failure), tempfile.TemporaryDirectory() as temporary_directory:
                root = Path(temporary_directory)
                build_directory = root / "build"
                self._write_package(build_directory, "alpha")
                manifest_path = build_directory / "packages/alpha/package.json"
                manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
                manifest["version"] = "1.0.0"
                manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
                environment = build_directory / build_tool.DEVELOPER_ENVIRONMENT_DIRECTORY
                environment.mkdir()
                (environment / "keep").write_text("previous", encoding="utf-8")
                if failure != "missing":
                    with tarfile.open(root / "alpha-1.0.0-test-sdk.tar.xz", "w:xz") as archive:
                        payload = json.dumps({} if failure == "mismatch" else manifest).encode()
                        member = tarfile.TarInfo("share/isaacsim/packages/alpha/package.json")
                        member.size = len(payload)
                        archive.addfile(member, io.BytesIO(payload))
                        if failure == "traversal":
                            archive.addfile(tarfile.TarInfo("../escape"))
                        elif failure == "link-escape":
                            link = tarfile.TarInfo("escape-link")
                            link.type = tarfile.SYMTYPE
                            link.linkname = "../escape"
                            archive.addfile(link)
                        elif failure == "count":
                            archive.addfile(tarfile.TarInfo("extra"))
                with (
                    mock.patch.object(build_tool.sysconfig, "get_platform", return_value="test"),
                    mock.patch.object(
                        build_tool,
                        "SDK_ARCHIVE_MAX_BYTES",
                        1 if failure == "size" else build_tool.SDK_ARCHIVE_MAX_BYTES,
                    ),
                    mock.patch.object(
                        build_tool,
                        "SDK_ARCHIVE_MAX_MEMBERS",
                        1 if failure == "count" else build_tool.SDK_ARCHIVE_MAX_MEMBERS,
                    ),
                    mock.patch.object(build_tool, "_run") as install,
                    self.assertRaises((RuntimeError, tarfile.FilterError)),
                ):
                    build_tool._materialize_developer_environment(
                        Path("/cmake"), build_directory, "Release", sdk_archives=root
                    )
                install.assert_not_called()
                self.assertEqual((environment / "keep").read_text(), "previous")
                self.assertFalse(list(build_directory.glob(".developer-environment-*")))
                self.assertFalse((build_directory / "escape").exists())

    def test_materialize_developer_environment_preserves_previous_tree_after_failure(self) -> None:
        """Keep the last complete environment when component installation fails."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            build_directory = Path(temporary_directory)
            self._write_package(build_directory, "alpha")
            environment_path = build_directory / build_tool.DEVELOPER_ENVIRONMENT_DIRECTORY
            environment_path.mkdir()
            sentinel = environment_path / "previous"
            sentinel.touch()

            with (
                mock.patch.object(
                    build_tool,
                    "_run",
                    side_effect=subprocess.CalledProcessError(1, ["cmake", "--install"]),
                ),
                self.assertRaises(subprocess.CalledProcessError),
            ):
                build_tool._materialize_developer_environment(Path("/cmake"), build_directory, "Release")

            self.assertTrue(sentinel.is_file())
            self.assertEqual(list(build_directory.glob(".developer-environment-*")), [])

    def test_materialize_developer_environment_reuses_and_invalidates_installed_tree(self) -> None:
        """Reuse equivalent inputs and repair changed sources, dependencies, or installed files."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            source = root / "source"
            source.mkdir()
            header = source / "api.h"
            header.write_text("before", encoding="utf-8")
            dependency = root / "dependency"
            dependency.mkdir()
            runtime = dependency / "runtime.so"
            runtime.write_bytes(b"a" * 70000)
            build = root / "build"
            self._write_package(build, "alpha")
            (build / "CMakeCache.txt").write_text(f"DEPENDENCY_ROOT:PATH={dependency}\n", encoding="utf-8")
            environment = build / build_tool.DEVELOPER_ENVIRONMENT_DIRECTORY

            def install(command: list[object], **_: object) -> None:
                prefix = Path(command[command.index("--prefix") + 1])
                (prefix / "lib" / "cmake").mkdir(parents=True, exist_ok=True)
                (prefix / "python").mkdir(exist_ok=True)
                (prefix / "lib" / "api.h").write_text(header.read_text(encoding="utf-8"), encoding="utf-8")

            with (
                mock.patch.object(build_tool, "LIBRARIES_DIRECTORY", source),
                mock.patch.object(build_tool, "REPOSITORY_ROOT", root),
                mock.patch.object(build_tool, "_run", side_effect=install) as run,
            ):

                def materialize() -> tuple[str, ...]:
                    """Publish or reuse the fixture's developer installation.

                    Returns:
                        Installed package components.
                    """
                    return build_tool._materialize_developer_environment(Path("/cmake"), build, "Release")

                materialize()
                run.reset_mock()
                materialize()
                run.assert_not_called()

                # Equivalent generated metadata and bytecode do not require another copy.
                (build / "CMakeCache.txt").touch()
                with (build / "CMakeCache.txt").open("a", encoding="utf-8") as cache:
                    cache.write("\n//Generated diagnostic\n_Python_Interpreter_REASON_FAILURE:INTERNAL=\n")
                (build / "build.ninja").write_text("Regenerated build graph", encoding="utf-8")
                (build / "_build" / "test-reports").mkdir(parents=True)
                (build / "source-libraries-python-alpha.xml").write_text("Test results", encoding="utf-8")
                (environment / "python" / "__pycache__").mkdir()
                (environment / "python" / "__pycache__" / "ignored.pyc").touch()
                materialize()
                run.assert_not_called()

                with (build / "CMakeCache.txt").open("a", encoding="utf-8") as cache:
                    cache.write("\nCMAKE_BUILD_TYPE:STRING=Release\n")
                materialize()
                self.assertEqual(run.call_count, 3)
                run.reset_mock()

                header.write_text("after", encoding="utf-8")
                materialize()
                self.assertEqual(run.call_count, 3)
                self.assertEqual((environment / "lib" / "api.h").read_text(encoding="utf-8"), "after")
                run.reset_mock()

                runtime.write_bytes(b"b" * 70000)
                materialize()
                self.assertEqual(run.call_count, 3)
                run.reset_mock()

                (environment / "lib" / "api.h").write_text("wrong", encoding="utf-8")
                materialize()
                self.assertEqual(run.call_count, 3)
                run.reset_mock()

                (environment / "lib" / "api.h").unlink()
                materialize()
                self.assertEqual(run.call_count, 3)
                run.reset_mock()

                header.write_text("newer", encoding="utf-8")
                run.side_effect = subprocess.CalledProcessError(1, ["cmake", "--install"])
                with self.assertRaises(subprocess.CalledProcessError):
                    materialize()
                self.assertEqual((environment / "lib" / "api.h").read_text(encoding="utf-8"), "after")
                self.assertEqual(list(build.glob(".developer-environment-*")), [])

    @unittest.skipIf(os.name == "nt", "Symlink creation requires additional Windows privileges")
    def test_installation_digest_tracks_directory_links_without_cycles(self) -> None:
        """Track dependency contents through links and terminate on recursive links."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            dependency = root / "dependency"
            dependency.mkdir()
            payload = dependency / "payload"
            payload.write_text("first", encoding="utf-8")
            tree = root / "tree"
            tree.mkdir()
            (tree / "linked").symlink_to(dependency, target_is_directory=True)
            os.mkfifo(tree / "pipe")
            (dependency / "cycle").symlink_to(tree, target_is_directory=True)
            before = build_tool._installation_tree_digest(tree)
            payload.write_text("other", encoding="utf-8")
            self.assertNotEqual(before, build_tool._installation_tree_digest(tree))

    def test_ensure_developer_environment_reuses_complete_directory(self) -> None:
        """Keep the build-owned environment during ordinary local test-only runs."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            build_directory = Path(temporary_directory)
            environment_path = build_directory / build_tool.DEVELOPER_ENVIRONMENT_DIRECTORY
            (environment_path / "lib" / "cmake").mkdir(parents=True)
            (environment_path / "python").mkdir()

            with mock.patch.object(build_tool, "_materialize_developer_environment") as materialize:
                build_tool._ensure_developer_environment(Path("/cmake"), build_directory, "Release")

            materialize.assert_not_called()

    def test_ensure_developer_environment_restores_omitted_artifact_directory(self) -> None:
        """Select local installation or SDK restoration independently of the runner environment."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            build_directory = Path(temporary_directory)
            cmake = Path("/cmake")
            for archives in ("", "sdk-artifacts"):
                with (
                    self.subTest(archives=archives),
                    mock.patch.dict(os.environ, {"ISAACSIM_TEST_SDK_ARCHIVES": archives}),
                    mock.patch.object(build_tool, "_materialize_developer_environment") as materialize,
                ):
                    build_tool._ensure_developer_environment(cmake, build_directory, "Release")
                    expected = {"sdk_archives": Path(archives)} if archives else {}
                    materialize.assert_called_once_with(cmake, build_directory, "Release", **expected)

    def test_ctest_rejects_retired_or_unknown_shards(self) -> None:
        """Do not silently run all tests for an unsupported shard name."""
        for group in ("asset", "simulation", "rendering", "other", "typo"):
            with self.subTest(group=group), mock.patch.dict(os.environ, {"ISAACSIM_LIBRARY_TEST_GROUP": group}):
                with self.assertRaisesRegex(ValueError, "Unknown library test group"):
                    build_tool._run_tests(Path("cmake"), Path("unused"), "Release", None, None, None, None, None)

    def test_full_run_rebuilds_partial_developer_environment(self) -> None:
        """A preceding shard must not leave later full-suite runs with missing packages."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            prefix = root / build_tool.DEVELOPER_ENVIRONMENT_DIRECTORY
            (prefix / "lib/cmake").mkdir(parents=True)
            (prefix / "python").mkdir()
            (prefix / ".test-package-groups.json").write_text('["isaacsim_asset"]')
            with (
                mock.patch.dict(os.environ, {"ISAACSIM_LIBRARY_TEST_GROUP": "", "ISAACSIM_TEST_SDK_ARCHIVES": ""}),
                mock.patch.object(build_tool, "_materialize_developer_environment") as materialize,
            ):
                build_tool._ensure_developer_environment(Path("cmake"), root, "Release")
            materialize.assert_called_once_with(Path("cmake"), root, "Release")

    def test_read_developer_environment_components_rejects_incomplete_package(self) -> None:
        """Refuse to publish an environment missing one declared package surface."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            build_directory = Path(temporary_directory)
            package_directory = build_directory / "packages" / "alpha"
            package_directory.mkdir(parents=True)
            package_directory.joinpath("package.json").write_text(
                '{"complete": false, "components": {}}\n', encoding="utf-8"
            )

            with self.assertRaisesRegex(RuntimeError, "incomplete"):
                build_tool._read_developer_environment_components(build_directory)

    def test_remove_owned_directory_rejects_redirected_root(self) -> None:
        """Never follow a generated environment root redirected outside the build tree."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            external_directory = root / "external"
            redirected_directory = root / "redirected"
            external_directory.mkdir()
            sentinel = external_directory / "sentinel"
            sentinel.touch()
            try:
                redirected_directory.symlink_to(external_directory, target_is_directory=True)
            except OSError as error:
                self.skipTest(f"Directory symlinks are unavailable: {error}")

            with self.assertRaisesRegex(RuntimeError, "redirected"):
                build_tool._remove_owned_directory(redirected_directory)

            self.assertTrue(sentinel.is_file())

    def test_developer_environment_lock_allows_readers_and_blocks_replacement(self) -> None:
        """Allow concurrent examples while a replacement waits for all readers."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            build_directory = Path(temporary_directory) / "isaacsim-libraries-release"
            reader_entered = threading.Event()
            release_reader = threading.Event()
            writer_started = threading.Event()
            writer_entered = threading.Event()

            def read_environment() -> None:
                with build_tool._developer_environment_lock(build_directory, exclusive=False):
                    reader_entered.set()
                    release_reader.wait(timeout=2)

            def replace_environment() -> None:
                writer_started.set()
                with build_tool._developer_environment_lock(build_directory, exclusive=True):
                    writer_entered.set()

            reader = threading.Thread(target=read_environment, daemon=True)
            writer = threading.Thread(target=replace_environment, daemon=True)
            try:
                with build_tool._developer_environment_lock(build_directory, exclusive=False):
                    reader.start()
                    self.assertTrue(reader_entered.wait(timeout=2))
                    writer.start()
                    self.assertTrue(writer_started.wait(timeout=2))
                    self.assertFalse(writer_entered.wait(timeout=0.1))
                    release_reader.set()
                    reader.join(timeout=2)
                    self.assertFalse(reader.is_alive())
                    self.assertFalse(writer_entered.is_set())

                self.assertTrue(writer_entered.wait(timeout=2))
            finally:
                release_reader.set()
                reader.join(timeout=2)
                if writer.ident is not None:
                    writer.join(timeout=2)

            self.assertFalse(reader.is_alive())
            self.assertFalse(writer.is_alive())


class ArtifactStateTests(unittest.TestCase):
    """Test the single completed-build state contract."""

    def _create_repository(self, root: Path) -> Path:
        """Create the required state inputs and return the library source root.

        Args:
            root: Root directory to process.

        Returns:
            The resulting value.
        """
        libraries_directory = root / "source" / "libraries"
        for relative_path in build_tool.ARTIFACT_INPUT_PATHS:
            path = root / relative_path
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(f"{relative_path.as_posix()}\n", encoding="utf-8")
        libraries_directory.mkdir(parents=True, exist_ok=True)
        (libraries_directory / "authored.cpp").write_text("int value = 1;\n", encoding="utf-8")
        return libraries_directory

    def test_validate_artifact_state_accepts_matching_full_build(self) -> None:
        """Accept a completed full build while every immutable input still matches."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            libraries_directory = self._create_repository(root)
            build_directory = root / "build"
            state = build_tool._artifact_state_inputs(
                configuration="Release",
                profile="standard",
                dependency_profile="locked",
                repository_root=root,
                libraries_directory=libraries_directory,
            )
            build_tool._write_json_atomically(
                build_directory / build_tool.ARTIFACT_STATE_FILE,
                {**state, "repository_root": root.as_posix(), "targets": ["all"]},
            )

            producer_root = build_tool._validate_artifact_state(
                build_directory,
                configuration="Release",
                profile="standard",
                dependency_profile="locked",
                repository_root=root,
                libraries_directory=libraries_directory,
            )
            self.assertEqual(producer_root, root.as_posix())

    def test_deferred_developer_artifact_is_accepted_after_restoration(self) -> None:
        """Preserve the example/benchmark contract when CI defers developer installation."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            libraries = self._create_repository(root)
            build = root / "build"
            manifest = build / "packages/alpha/package.json"
            manifest.parent.mkdir(parents=True)
            components = {surface: f"alpha-{surface}" for surface in build_tool.DEVELOPER_ENVIRONMENT_SURFACES}
            manifest.write_text(json.dumps({"complete": True, "components": components}))
            state = build_tool._artifact_state_inputs(
                configuration="Release",
                profile="standard",
                dependency_profile="locked",
                repository_root=root,
                libraries_directory=libraries,
            )
            with mock.patch.object(build_tool, "_artifact_state_inputs", return_value=state):
                build_tool._write_artifact_state(
                    build,
                    configuration="Release",
                    profile="standard",
                    dependency_profile="locked",
                    target=None,
                    developer_environment_components=build_tool._read_developer_environment_components(build),
                )
            with self.assertRaisesRegex(models.ExampleError, "missing or redirected"):
                example_build._validate_developer_artifact_state(root, build, "Release")

            def install(command: list[object], **kwargs: object) -> None:
                prefix = Path(command[command.index("--prefix") + 1])
                (prefix / "lib/cmake").mkdir(parents=True, exist_ok=True)
                (prefix / "python").mkdir(exist_ok=True)

            with (
                mock.patch.dict(os.environ, {"ISAACSIM_TEST_SDK_ARCHIVES": ""}),
                mock.patch.object(build_tool, "_developer_environment_inputs", return_value=None),
                mock.patch.object(build_tool, "_run", side_effect=install),
            ):
                build_tool._ensure_developer_environment(Path("cmake"), build, "Release")
            self.assertEqual(
                example_build._validate_developer_artifact_state(root, build, "Release"),
                build / "developer-environment",
            )

    def test_validate_artifact_state_rejects_changed_input(self) -> None:
        """Reject test-only execution after launcher or manifest inputs change."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            libraries_directory = self._create_repository(root)
            build_directory = root / "build"
            state = build_tool._artifact_state_inputs(
                configuration="Release",
                profile="standard",
                dependency_profile="locked",
                repository_root=root,
                libraries_directory=libraries_directory,
            )
            build_tool._write_json_atomically(
                build_directory / build_tool.ARTIFACT_STATE_FILE,
                {**state, "repository_root": root.as_posix(), "targets": ["all"]},
            )
            (root / "tools" / "pixi_run.py").write_text("changed\n", encoding="utf-8")

            with self.assertRaisesRegex(RuntimeError, "stale"):
                build_tool._validate_artifact_state(
                    build_directory,
                    configuration="Release",
                    profile="standard",
                    dependency_profile="locked",
                    repository_root=root,
                    libraries_directory=libraries_directory,
                )

    def test_validate_artifact_state_rejects_changed_license_collector(self) -> None:
        """Reject artifact reuse after the dependency-license collector changes."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            libraries_directory = self._create_repository(root)
            build_directory = root / "build"
            state = build_tool._artifact_state_inputs(
                configuration="Release",
                profile="standard",
                dependency_profile="locked",
                repository_root=root,
                libraries_directory=libraries_directory,
            )
            build_tool._write_json_atomically(
                build_directory / build_tool.ARTIFACT_STATE_FILE,
                {**state, "repository_root": root.as_posix(), "targets": ["all"]},
            )
            (root / "tools" / "pixi_licenses.py").write_text("changed\n", encoding="utf-8")

            with self.assertRaisesRegex(RuntimeError, "stale"):
                build_tool._validate_artifact_state(
                    build_directory,
                    configuration="Release",
                    profile="standard",
                    dependency_profile="locked",
                    repository_root=root,
                    libraries_directory=libraries_directory,
                )

    def test_validate_artifact_state_rejects_partial_build(self) -> None:
        """Reject test-only execution after a target-limited build."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            libraries_directory = self._create_repository(root)
            build_directory = root / "build"
            state = build_tool._artifact_state_inputs(
                configuration="Release",
                profile="standard",
                dependency_profile="locked",
                repository_root=root,
                libraries_directory=libraries_directory,
            )
            build_tool._write_json_atomically(
                build_directory / build_tool.ARTIFACT_STATE_FILE,
                {**state, "repository_root": root.as_posix(), "targets": ["isaacsim_common"]},
            )

            with self.assertRaisesRegex(RuntimeError, "partial"):
                build_tool._validate_artifact_state(
                    build_directory,
                    configuration="Release",
                    profile="standard",
                    dependency_profile="locked",
                    repository_root=root,
                    libraries_directory=libraries_directory,
                )

    def test_relocate_cmake_metadata_updates_cache_test_and_install_files(self) -> None:
        """Retarget transferred build metadata to the consuming checkout."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            build_directory = root / "build"
            nested = build_directory / "module"
            nested.mkdir(parents=True)
            old_root = "C:/g/producer"
            new_root = Path("C:/g/consumer")
            old_native_root = old_root.replace("/", "\\")
            new_native_root = new_root.as_posix().replace("/", "\\")
            old_escaped_root = old_root.replace("/", "\\\\")
            new_escaped_root = new_root.as_posix().replace("/", "\\\\")
            top_level = build_directory / "CTestTestfile.cmake"
            child = nested / "CTestTestfile.cmake"
            install = nested / "cmake_install.cmake"
            install_index = build_directory / "CMakeFiles" / "InstallScripts.json"
            dart = build_directory / "DartConfiguration.tcl"
            cache = build_directory / "CMakeCache.txt"
            compile_commands = build_directory / "compile_commands.json"
            compile_commands.write_text(
                f'[{{"directory": "{old_root}/build", "command": "c++ -I{old_root}/source -c x.cpp", '
                f'"file": "{old_root}/source/x.cpp"}}]\n',
                encoding="utf-8",
            )
            top_level.write_text(
                f'add_test(test "{old_root}/.pixi/envs/build-driver/python.exe" '
                f'"--python={old_escaped_root}\\\\.pixi\\\\envs\\\\build-driver\\\\python.exe" '
                f'"--cmake={old_root}/.pixi/envs/build-driver/Library/bin/cmake.exe" '
                f'"--make-program={old_root}/.pixi/envs/build-driver/Library/bin/ninja.exe")\n',
                encoding="utf-8",
            )
            child.write_text(
                f'set_tests_properties(test PROPERTIES WORKING_DIRECTORY "{old_root}/source")\n', encoding="utf-8"
            )
            install.write_text(f'include("{old_root}/build/module/cmake_install.cmake")\n', encoding="utf-8")
            dart.write_text(f"BuildDirectory: {old_root}/build\n", encoding="utf-8")
            install_index.parent.mkdir()
            install_index.write_text(
                f'{{"InstallScripts":["{old_root}/build/cmake_install.cmake"]}}\n',
                encoding="utf-8",
            )
            cache.write_text(
                f"Python_EXECUTABLE:FILEPATH={old_native_root}\\.pixi\\envs\\build-driver\\python.exe\n",
                encoding="utf-8",
            )

            build_tool._relocate_cmake_metadata(build_directory, old_root, new_root)

            self.assertNotIn(old_root, top_level.read_text(encoding="utf-8"))
            self.assertNotIn(old_escaped_root, top_level.read_text(encoding="utf-8"))
            self.assertNotIn(old_root, child.read_text(encoding="utf-8"))
            self.assertNotIn(old_root, install.read_text(encoding="utf-8"))
            self.assertNotIn(old_root, install_index.read_text(encoding="utf-8"))
            self.assertEqual(dart.read_text(encoding="utf-8"), f"BuildDirectory: {new_root.as_posix()}/build\n")
            self.assertNotIn(old_native_root, cache.read_text(encoding="utf-8"))
            self.assertNotIn(old_root, compile_commands.read_text(encoding="utf-8"))
            self.assertEqual(
                json.loads(compile_commands.read_text(encoding="utf-8"))[0]["file"],
                f"{new_root.as_posix()}/source/x.cpp",
            )
            self.assertIn(new_root.as_posix(), top_level.read_text(encoding="utf-8"))
            self.assertIn(new_escaped_root, top_level.read_text(encoding="utf-8"))
            self.assertIn(
                f"{new_root.as_posix()}/.pixi/envs/build-driver/Library/bin/ninja.exe",
                top_level.read_text(encoding="utf-8"),
            )
            self.assertIn(new_root.as_posix(), install.read_text(encoding="utf-8"))
            self.assertIn(new_root.as_posix(), install_index.read_text(encoding="utf-8"))
            self.assertIn(new_native_root, cache.read_text(encoding="utf-8"))

            build_tool._relocate_cmake_metadata(build_directory, old_root, new_root)

    def test_relocate_cmake_metadata_preserves_embedded_old_rpath(self) -> None:
        """Install a relocated binary using the RPATH still embedded at build time."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            build_directory = Path(temporary_directory)
            old_root = "/builds/producer"
            new_root = Path("/builds/consumer")
            install = build_directory / "cmake_install.cmake"
            install.write_text(
                f'file(INSTALL DESTINATION "${{CMAKE_INSTALL_PREFIX}}/lib" '
                f'TYPE SHARED_LIBRARY FILES "{old_root}/build/libexample.so")\n'
                'file(RPATH_CHANGE FILE "${CMAKE_INSTALL_PREFIX}/lib/libexample.so"\n'
                f'  OLD_RPATH "{old_root}/build/lib:{old_root}/.pixi/lib:"\n'
                '  NEW_RPATH "$ORIGIN")\n',
                encoding="utf-8",
            )

            build_tool._relocate_cmake_metadata(build_directory, old_root, new_root)
            expected = install.read_text(encoding="utf-8")
            self.assertIn(f'FILES "{new_root.as_posix()}/build/libexample.so"', expected)
            self.assertIn(f'OLD_RPATH "{old_root}/build/lib:{old_root}/.pixi/lib:"', expected)
            self.assertIn('NEW_RPATH "$ORIGIN"', expected)

            build_tool._relocate_cmake_metadata(build_directory, old_root, new_root)
            self.assertEqual(expected, install.read_text(encoding="utf-8"))

    def test_relocate_cmake_metadata_rejects_mismatched_artifact_state(self) -> None:
        """Fail clearly when metadata does not match its recorded producer checkout."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            build_directory = Path(temporary_directory)
            (build_directory / "CTestTestfile.cmake").write_text(
                'add_test(test "C:/g/actual/python.exe")\n',
                encoding="utf-8",
            )

            with self.assertRaisesRegex(RuntimeError, "does not reference its recorded producer root"):
                build_tool._relocate_cmake_metadata(
                    build_directory,
                    "C:/g/recorded",
                    Path("C:/g/consumer"),
                )


class ArgumentTests(unittest.TestCase):
    """Test standalone build argument contracts."""

    def test_clean_preserves_other_outputs_in_shared_build_root(self) -> None:
        """Remove only the selected library build from the shared output directory."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory) / "_build"
            selected = root / "isaacsim-libraries-release"
            selected.mkdir(parents=True)
            retained = [
                root / name / "keep.txt"
                for name in ("examples", "docs", "isaacsim-libraries-debug", "isaacsim-libraries-target-deps")
            ]
            for path in retained:
                path.parent.mkdir()
                path.write_text("Keep this output.\n")
            with (
                mock.patch.object(build_tool, "BUILD_ROOT", root),
                mock.patch.object(build_tool.sys, "argv", ["build.py", "--clean", "-r"]),
            ):
                self.assertEqual(build_tool._main(), 0)
            self.assertFalse(selected.exists())
            for path in retained:
                self.assertEqual(path.read_text(), "Keep this output.\n")

    def test_invalid_test_group_fails_before_build_setup(self) -> None:
        """Reject obsolete partitions before rebuilding or restoring any environment."""
        for group in ("asset", "simulation", "rendering", "other", "typo"):
            for action in ("--test", "--test-only"):
                with (
                    self.subTest(group=group, action=action),
                    mock.patch.dict(os.environ, {"ISAACSIM_LIBRARY_TEST_GROUP": group}),
                    mock.patch.object(build_tool.sys, "argv", ["build.py", action]),
                    mock.patch.object(build_tool, "_get_build_directory") as setup,
                    mock.patch.object(build_tool, "_materialize_developer_environment") as materialize,
                    mock.patch.object(build_tool, "_run") as run,
                    self.assertRaises(SystemExit) as failure,
                ):
                    build_tool._main()
                self.assertEqual(failure.exception.code, 2)
                setup.assert_not_called()
                materialize.assert_not_called()
                run.assert_not_called()

    def test_current_test_groups_are_accepted_during_argument_parsing(self) -> None:
        """Both current partitions and the complete suite remain valid."""
        for group in ("", "native", "python"):
            for action in ("--test", "--test-only"):
                with (
                    self.subTest(group=group, action=action),
                    mock.patch.dict(os.environ, {"ISAACSIM_LIBRARY_TEST_GROUP": group}),
                    mock.patch.object(build_tool.sys, "argv", ["build.py", action]),
                ):
                    arguments = build_tool._parse_arguments()
                self.assertTrue(arguments.test or arguments.test_only)

    def test_skip_developer_environment_requires_build_without_tests(self) -> None:
        """Do not allow a producer-only optimization to omit files needed by local tests."""
        cases = (
            [],
            *(
                ["--rebuild", action]
                for action in (
                    "--test",
                    "--test-only",
                    "--clean",
                    "--generate",
                    "--pull-only",
                    "--validate-wheelhouse=dist",
                )
            ),
        )
        for extra in cases:
            with self.subTest(arguments=extra):
                with mock.patch.object(build_tool.sys, "argv", ["build.py", "--skip-developer-environment", *extra]):
                    with self.assertRaises(SystemExit):
                        build_tool._parse_arguments()

    def test_wheel_jobs_requires_wheels_and_positive_count(self) -> None:
        """Reject unused or invalid wheel concurrency settings."""
        for arguments in (["--wheel-jobs", "2"], ["--wheel", "--wheel-jobs", "0"]):
            with self.subTest(arguments=arguments):
                with mock.patch.object(build_tool.sys, "argv", ["build.py", *arguments]):
                    with self.assertRaises(SystemExit):
                        build_tool._parse_arguments()

    def test_install_profile_options_require_wheelhouse_validation(self) -> None:
        """Reject profile selectors that would otherwise be silently ignored during a build."""
        for option, value in (
            ("--install-requirement", "isaacsim-rendering[lite-gl]"),
            ("--forbid-distribution", "ovrtx"),
        ):
            with self.subTest(option=option):
                with mock.patch.object(build_tool.sys, "argv", ["build.py", option, value]):
                    with self.assertRaises(SystemExit):
                        build_tool._parse_arguments()
                with mock.patch.object(
                    build_tool.sys, "argv", ["build.py", "--validate-wheelhouse", "dist", option, value]
                ):
                    arguments = build_tool._parse_arguments()
                self.assertEqual(arguments.validate_wheelhouse, Path("dist"))

    def test_wheelhouse_validation_forwards_profile_options(self) -> None:
        """Preserve selected extras and absence assertions in the validation subprocess."""
        with mock.patch.object(build_tool, "_run") as run:
            build_tool._validate_wheelhouse(
                Path("python"),
                Path("dist"),
                Path("metrics.json"),
                Path("runtime"),
                Path("schemas"),
                ["isaacsim-rendering[lite-gl]"],
                ["ovrtx"],
            )
        self.assertEqual(
            run.call_args.args[0][-4:],
            ["--requirement", "isaacsim-rendering[lite-gl]", "--forbid-distribution", "ovrtx"],
        )

    def test_test_jobs_require_a_test_action(self) -> None:
        """Reject CTest parallelism when no test run was requested."""
        with mock.patch.object(build_tool.sys, "argv", ["build.py", "--test-jobs", "8"]):
            with self.assertRaises(SystemExit):
                build_tool._parse_arguments()

    def test_test_jobs_must_be_positive(self) -> None:
        """Reject invalid CTest worker counts."""
        with mock.patch.object(build_tool.sys, "argv", ["build.py", "--test", "--test-jobs", "0"]):
            with self.assertRaises(SystemExit):
                build_tool._parse_arguments()

    def test_pull_only_is_a_standalone_action(self) -> None:
        """Allow dependency population without configuring a build."""
        with mock.patch.object(build_tool.sys, "argv", ["build.py", "--pull-only"]):
            arguments = build_tool._parse_arguments()

        self.assertTrue(arguments.pull_only)

    def test_restore_only_is_a_standalone_action(self) -> None:
        """Allow retargeting a CI build tree without configuring, building, or testing it."""
        with mock.patch.object(build_tool.sys, "argv", ["build.py", "-r", "--restore-only"]):
            arguments = build_tool._parse_arguments()

        self.assertTrue(arguments.restore_only)

    def test_restore_only_rejects_build_and_test_options(self) -> None:
        """Reject restore requests that also ask to build, configure, or test."""
        for extra in (["--test-only"], ["--generate"], ["--rebuild"], ["--pull-only"], ["--wheel"]):
            with self.subTest(extra=extra):
                with mock.patch.object(build_tool.sys, "argv", ["build.py", "--restore-only", *extra]):
                    with self.assertRaises(SystemExit):
                        build_tool._parse_arguments()

    def test_pull_only_rejects_build_options(self) -> None:
        """Reject ambiguous dependency-only and build requests."""
        with mock.patch.object(build_tool.sys, "argv", ["build.py", "--pull-only", "--no-pull"]):
            with self.assertRaises(SystemExit):
                build_tool._parse_arguments()


class ExecutableTests(unittest.TestCase):
    """Test fail-closed validation of locked Pixi executables."""

    @unittest.skipIf(sys.platform == "win32", "POSIX permissions are unavailable on Windows.")
    def test_require_executable_rejects_non_executable_file(self) -> None:
        """Do not mutate a malformed locked environment to make it usable."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            executable = Path(temporary_directory) / "cmake"
            executable.write_bytes(b"test")
            executable.chmod(0o600)

            with self.assertRaisesRegex(RuntimeError, "Pinned CMake is not executable"):
                build_tool._require_executable(executable, "Pinned CMake")

    def test_require_executable_rejects_missing_file(self) -> None:
        """Report a missing locked tool without manufacturing a fallback copy."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            executable = Path(temporary_directory) / "missing"
            with self.assertRaisesRegex(RuntimeError, "Pinned CTest is missing"):
                build_tool._require_executable(executable, "Pinned CTest")


class JUnitReportingTests(unittest.TestCase):
    """Keep detailed results without counting their enclosing runners twice."""

    def test_combined_report_keeps_native_cases_and_replaces_python_wrapper(self) -> None:
        """Report the real cases and outcomes while preserving the original XML."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            ctest = root / "ctest.xml"
            original = (
                '<testsuite><testcase name="native" time="2"/>'
                '<testcase name="tests-python-alpha" time="12"/>'
                '<testcase name="tests-python-import-registration" time="1"/></testsuite>'
            )
            ctest.write_text(original)
            (root / "source-libraries-python-alpha.xml").write_text(
                '<testsuites><testsuite><testcase classname="alpha" name="first" time="4"/>'
                '<testcase classname="alpha" name="second" time="5"><skipped/></testcase>'
                "</testsuite></testsuites>"
            )
            build_tool._write_combined_junit(root, ctest)
            suite = element_tree.parse(root / "source-libraries-junit.xml").getroot()
            self.assertEqual(
                [case.get("name") for case in suite], ["native", "first", "second", "tests-python-import-registration"]
            )
            self.assertEqual(suite.get("tests"), "4")
            self.assertEqual(suite.get("skipped"), "1")
            self.assertEqual(float(suite.get("time")), 12)
            self.assertEqual(ctest.read_text(), original)

    def test_combined_report_replaces_snippet_wrapper(self) -> None:
        """Report each documentation snippet program instead of its enclosing CTest case."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            ctest = root / "ctest.xml"
            ctest.write_text('<testsuite><testcase name="tests-snippets-alpha" time="9"/></testsuite>')
            (root / "source-libraries-snippets-alpha.xml").write_text(
                '<testsuite><testcase classname="snippets" name="share.py" time="3"/>'
                '<testcase classname="snippets" name="pick.py" time="4"><failure/></testcase></testsuite>'
            )
            build_tool._write_combined_junit(root, ctest)
            suite = element_tree.parse(root / "source-libraries-junit.xml").getroot()
            self.assertEqual([case.get("name") for case in suite], ["share.py", "pick.py"])
            self.assertEqual(suite.get("failures"), "1")

    def test_combined_report_replaces_context_contract_wrapper(self) -> None:
        """Report each context contract check instead of its enclosing CTest case."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            ctest = root / "ctest.xml"
            ctest.write_text('<testsuite><testcase name="tests-context-contracts" time="9"/></testsuite>')
            (root / "source-libraries-context-contracts.xml").write_text(
                '<testsuite><testcase classname="contracts" name="test_a[usd]" time="3"/>'
                '<testcase classname="contracts" name="test_a[joined]" time="4"><failure/></testcase></testsuite>'
            )
            build_tool._write_combined_junit(root, ctest)
            suite = element_tree.parse(root / "source-libraries-junit.xml").getroot()
            self.assertEqual([case.get("name") for case in suite], ["test_a[usd]", "test_a[joined]"])
            self.assertEqual(suite.get("failures"), "1")

    def test_combined_examples_report_replaces_both_enclosing_levels(self) -> None:
        """Keep integration checks alongside individual examples, counted once."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            ctest = root / "ctest.xml"
            ctest.write_text('<testsuite><testcase name="tests-examples" time="30"/></testsuite>')
            (root / "source-libraries-examples-phases.xml").write_text(
                '<testsuite><testcase name="Install workspace" time="2"/>'
                '<testcase name="Validate the untouched examples collection and test its examples" time="25"/>'
                '<testcase name="Check installer" time="1"/></testsuite>'
            )
            (root / "source-libraries-examples-cases.xml").write_text(
                '<testsuite><testcase classname="example" name="smoke" time="20"/></testsuite>'
            )
            build_tool._write_combined_junit(root, ctest)
            suite = element_tree.parse(root / "source-libraries-junit.xml").getroot()
            self.assertEqual([case.get("name") for case in suite], ["Install workspace", "smoke", "Check installer"])
            self.assertEqual(float(suite.get("time")), 23)

    def test_unavailable_details_preserve_wrapper_failure(self) -> None:
        """Missing, empty, and interrupted XML must not hide a failed runner."""
        for detailed in (None, "<testsuite/>", "<testsuite><testcase"):
            with self.subTest(detailed=detailed), tempfile.TemporaryDirectory() as temporary:
                root = Path(temporary)
                ctest = root / "ctest.xml"
                ctest.write_text(
                    '<testsuite><testcase name="tests-python-alpha" time="10">'
                    '<failure message="Timeout"/></testcase></testsuite>'
                )
                if detailed is not None:
                    (root / "source-libraries-python-alpha.xml").write_text(detailed)
                build_tool._write_combined_junit(root, ctest)
                suite = element_tree.parse(root / "source-libraries-junit.xml").getroot()
                self.assertEqual(suite.get("tests"), "1")
                self.assertEqual(suite.get("failures"), "1")
                self.assertEqual(float(suite.get("time")), 10)

    def test_detailed_failure_replaces_wrapper_failure(self) -> None:
        """A pytest failure or collection error should appear only once."""
        for tag in ("failure", "error"):
            with self.subTest(tag=tag):
                wrapper = element_tree.fromstring('<testcase time="10"><failure/></testcase>')
                details = [element_tree.fromstring(f'<testcase time="8"><{tag}/></testcase>')]
                self.assertEqual(build_tool._expand_junit_case(wrapper, details), details)

    def test_failure_after_passing_details_is_retained_without_duplicate_time(self) -> None:
        """Preserve a crash after pytest has already written passing results."""
        wrapper = element_tree.fromstring('<testcase time="10"><failure message="Crash"/></testcase>')
        details = [element_tree.fromstring('<testcase time="8"/>')]
        cases = build_tool._expand_junit_case(wrapper, details)
        self.assertEqual(len(cases), 2)
        self.assertIsNotNone(cases[-1].find("failure"))
        self.assertEqual(sum(float(case.get("time")) for case in cases), 10)

    def test_timeout_after_failed_details_keeps_both_failures(self) -> None:
        """Do not mistake a CTest timeout for an already reported assertion failure."""
        wrapper = element_tree.fromstring('<testcase time="10" status="fail"><failure message="Timeout"/></testcase>')
        details = [element_tree.fromstring('<testcase time="8"><failure message="Assertion"/></testcase>')]
        cases = build_tool._expand_junit_case(wrapper, details)
        self.assertEqual(len(cases), 2)
        self.assertEqual(sum(float(case.get("time")) for case in cases), 10)
        self.assertEqual(cases[-1].find("failure").get("message"), "Timeout")

    def test_nested_abnormal_exit_survives_existing_example_failure(self) -> None:
        """Keep a killed example process alongside an earlier assertion, without duplicate time."""
        for status in (1, -9, 137, 3221225477):
            with self.subTest(status=status), tempfile.TemporaryDirectory() as temporary:
                root = Path(temporary)
                ctest = root / "ctest.xml"
                ctest.write_text(
                    '<testsuite><testcase name="tests-examples" time="30" status="fail">'
                    '<failure message="Failed"/></testcase></testsuite>'
                )
                (root / "source-libraries-examples-phases.xml").write_text(
                    '<testsuite><testcase name="Validate the untouched examples collection and test its examples" '
                    f'time="25" process_exit_code="{status}"><failure message="Process failed"/></testcase></testsuite>'
                )
                (root / "source-libraries-examples-cases.xml").write_text(
                    '<testsuite><testcase classname="example" name="smoke" time="15">'
                    '<failure message="Assertion"/></testcase></testsuite>'
                )
                build_tool._write_combined_junit(root, ctest)
                suite = element_tree.parse(root / "source-libraries-junit.xml").getroot()
                self.assertEqual(len(suite), 1 if status == 1 else 2)
                self.assertEqual(float(suite.get("time")), 15 if status == 1 else 25)
                self.assertEqual(int(suite.get("failures")), 1 if status == 1 else 2)

    def test_interrupted_preparation_is_collected_and_merged_builds_count_once(self) -> None:
        """Collect incremental preparation artifacts even before phase or execution reports exist."""
        for executed in (False, True):
            with self.subTest(executed=executed), tempfile.TemporaryDirectory() as temporary:
                root = Path(temporary)
                ctest = root / "ctest.xml"
                ctest.write_text(
                    '<testsuite><testcase name="tests-examples" time="20" status="fail">'
                    '<failure message="Timeout"/></testcase></testsuite>'
                )
                built = '<testcase classname="example" name="Build" time="9"/>'
                (root / "source-libraries-examples-cases-preparation.xml").write_text(f"<testsuite>{built}</testsuite>")
                if executed:
                    (root / "source-libraries-examples-cases.xml").write_text(
                        f'<testsuite>{built}<testcase classname="example" name="Run" time="5">'
                        '<failure message="Assertion"/></testcase></testsuite>'
                    )
                build_tool._write_combined_junit(root, ctest)
                suite = element_tree.parse(root / "source-libraries-junit.xml").getroot()
                names = [case.get("name") for case in suite]
                self.assertEqual(names.count("Build"), 1)
                self.assertEqual(names.count("Run"), int(executed))
                self.assertIn("tests-examples", names)
                self.assertEqual(float(suite.get("time")), 20)

    def test_run_tests_clears_stale_reports_and_publishes_failures(self) -> None:
        """Do not reuse old passing results when CTest fails before pytest starts."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / "CTestTestfile.cmake").touch()
            ctest = root / "ctest"
            ctest.touch()
            output = root / "ctest.xml"
            stale = [
                root / name
                for name in (
                    "source-libraries-python-alpha.xml",
                    "source-libraries-snippets-alpha.xml",
                    "source-libraries-context-contracts.xml",
                    "source-libraries-examples-phases.xml",
                    "source-libraries-examples-cases.xml",
                    "source-libraries-examples-cases-preparation.xml",
                    "source-libraries-junit.xml",
                    "ctest.xml",
                )
            ]
            for report in stale:
                report.write_text('<testsuite><testcase name="old" time="123"/></testsuite>')

            def fail_run(command: list[object], **kwargs: object) -> None:
                """Emulate CTest reporting a failure after a clean start.

                Args:
                    command: CTest invocation.
                    **kwargs: Keyword arguments passed to the runner.
                """
                self.assertFalse(any(report.exists() for report in stale))
                output.write_text(
                    '<testsuite><testcase name="tests-python-alpha" time="1"><failure/></testcase></testsuite>'
                )
                raise subprocess.CalledProcessError(8, command)

            with (
                mock.patch.object(build_tool, "_require_executable", return_value=ctest),
                mock.patch.object(build_tool, "_run", side_effect=fail_run),
            ):
                with self.assertRaises(subprocess.CalledProcessError):
                    build_tool._run_tests(root / "cmake", root, "Release", output, None, None, None, None)
            suite = element_tree.parse(root / "source-libraries-junit.xml").getroot()
            self.assertEqual(suite.get("tests"), "1")
            self.assertEqual(suite.get("failures"), "1")


class TestRunnerTests(unittest.TestCase):
    """Test CTest command construction and test-only orchestration."""

    def setUp(self) -> None:
        """Keep command tests independent of the host's runner allocation."""
        for patch in (
            mock.patch.object(build_tool._BUILD_RESOURCES, "available_cpu_count", return_value=16),
            mock.patch.dict(os.environ, {"CMAKE_BUILD_PARALLEL_LEVEL": "", "CTEST_PARALLEL_LEVEL": ""}),
        ):
            patch.start()
            self.addCleanup(patch.stop)

    def test_build_caps_cli_and_environment_jobs(self) -> None:
        """Never let an explicit or inherited compiler request exceed a two-CPU runner."""
        for requested, inherited, expected in ((None, "", 2), (64, "", 2), (1, "", 1), (None, "1", 1), (None, "64", 2)):
            with (
                self.subTest(requested=requested, inherited=inherited),
                mock.patch.object(build_tool._BUILD_RESOURCES, "available_cpu_count", return_value=2),
                mock.patch.dict(os.environ, {"CMAKE_BUILD_PARALLEL_LEVEL": inherited}),
                mock.patch.object(build_tool, "_run") as run,
            ):
                build_tool._build(Path("cmake"), Path("build"), "Release", None, requested)
                command = run.call_args.args[0]
                self.assertEqual(command[command.index("--parallel") + 1], expected)

    def test_invalid_worker_environment_names_the_setting(self) -> None:
        """Identify the environment setting that must be corrected before launching workers."""
        for name in ("CMAKE_BUILD_PARALLEL_LEVEL", "CTEST_PARALLEL_LEVEL"):
            for value in ("-1", "invalid"):
                with (
                    self.subTest(name=name, value=value),
                    mock.patch.dict(os.environ, {name: value}),
                    self.assertRaisesRegex(RuntimeError, f"{name} must be a positive integer"),
                ):
                    build_tool._worker_jobs(None, name)

    def test_ctest_and_child_compilers_share_the_cpu_budget(self) -> None:
        """Bound suite concurrency and reserve only a fraction of the CPUs for each child build."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "CTestTestfile.cmake").touch()
            (root / "ctest").touch()
            for budget, requested, inherited, expected in (
                (2, 8, "", 2),
                (8, 2, "", 2),
                (2, None, "", 2),
                (8, None, "2", 2),
                (2, None, "0", 2),
            ):
                with (
                    self.subTest(budget=budget, requested=requested, inherited=inherited),
                    mock.patch.object(build_tool._BUILD_RESOURCES, "available_cpu_count", return_value=budget),
                    mock.patch.dict(os.environ, {"CTEST_PARALLEL_LEVEL": inherited}),
                    mock.patch.object(build_tool, "_require_executable", return_value=root / "ctest"),
                    mock.patch.object(build_tool, "_run") as run,
                ):
                    build_tool._run_tests(root / "cmake", root, "Release", None, None, requested, None, None)
                    command = run.call_args.args[0]
                    self.assertEqual(command[command.index("--parallel") + 1], expected)
                    self.assertEqual(
                        run.call_args.kwargs["environment"]["CMAKE_BUILD_PARALLEL_LEVEL"], str(budget // expected)
                    )

    def test_ctest_shards_partition_every_configured_test_except_examples(self) -> None:
        """Separate locked suites while retaining native aliases and unfamiliar future tests."""
        expected = {
            "native": {
                "tests-isaacsim-rendering-full-rtx",
                "isaacsim-opengl-test-renderer",
                "tests-library-build-tool",
                "tests-install-contract-isaacsim_future",
                "future-test-name",
                "tests-python-isaacsim-physics_engines-newton",
            },
            "python": {
                "tests-python-isaacsim-rendering-full-rtx",
                "tests-python-isaacsim-physics_engines-physx",
                "tests-python-new-library",
                "tests-python-isaacsim-physics_engines-newton-extra",
            },
        }
        names = sorted(expected["native"] | expected["python"] | {"tests-examples"})
        inventory = json.dumps({"tests": [{"name": name} for name in names]})
        result = subprocess.CompletedProcess([], 0, stdout=inventory, stderr="")
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            for group, assigned in expected.items():
                with self.subTest(group=group), mock.patch.object(build_tool.subprocess, "run", return_value=result):
                    selection = build_tool._write_test_group_selection(Path("ctest"), root, "Release", group)
                self.assertEqual(set(selection.read_text().splitlines()), assigned)

    def test_ctest_partition_rejects_failed_or_invalid_enumeration(self) -> None:
        """Never turn an incomplete or malformed inventory into a passing empty shard."""
        inventories = (
            "not json",
            "[]",
            "{}",
            '{"tests": null}',
            '{"tests": []}',
            '{"tests": [{}]}',
            '{"tests": [{"name": null}]}',
            '{"tests": [{"name": ""}]}',
            '{"tests": [{"name": "a\\nb"}]}',
            '{"tests": [{"name": "a"}, {"name": "a"}]}',
            '{"tests": [{"name": "tests-examples"}]}',
            '{"tests": [{"name": "tests-python-only"}]}',
        )
        results = [subprocess.CompletedProcess([], 1, stdout="", stderr="CTest failed")]
        results.extend(subprocess.CompletedProcess([], 0, stdout=value, stderr="") for value in inventories)
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            for result in results:
                with (
                    self.subTest(output=result.stdout, status=result.returncode),
                    mock.patch.object(build_tool.subprocess, "run", return_value=result),
                    self.assertRaises(RuntimeError),
                ):
                    build_tool._write_test_group_selection(Path("ctest"), root, "Release", "native")
            self.assertFalse((root / "ctest-selection-native.txt").exists())

    def test_ctest_partition_preserves_configuration_and_user_filters(self) -> None:
        """Intersect exact shard membership with explicit caller selections at execution."""
        inventory = json.dumps({"tests": [{"name": "tests-python-future"}, {"name": "native-future"}]})
        result = subprocess.CompletedProcess([], 0, stdout=inventory, stderr="")
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            (root / "CTestTestfile.cmake").touch()
            ctest = root / "ctest"
            ctest.touch()
            with (
                mock.patch.dict(
                    os.environ, {"ISAACSIM_LIBRARY_TEST_GROUP": "python", "ISAACSIM_SHADER_CACHE_RUNTIME": ""}
                ),
                mock.patch.object(build_tool, "_require_executable", return_value=ctest),
                mock.patch.object(build_tool.subprocess, "run", return_value=result) as enumerate_tests,
                mock.patch.object(build_tool, "_run") as run,
            ):
                build_tool._run_tests(root / "cmake", root, "Debug", None, 60, 8, "future", "excluded")
                self.assertEqual(os.environ["ISAACSIM_LIBRARY_TEST_GROUP"], "python")
            self.assertEqual(
                run.call_args.kwargs,
                {"environment": {"CMAKE_BUILD_PARALLEL_LEVEL": "2", "ISAACSIM_LIBRARY_TEST_GROUP": None}},
            )
            enumeration_command = enumerate_tests.call_args.args[0]
            self.assertEqual(
                enumeration_command, [str(ctest), "--test-dir", str(root), "-C", "Debug", "--show-only=json-v1"]
            )
            command = run.call_args.args[0]
            selection = command[command.index("--tests-from-file") + 1]
            self.assertEqual(selection.read_text().splitlines(), ["tests-python-future"])
            self.assertEqual(command[command.index("-C") + 1], "Debug")
            self.assertEqual(command[command.index("-R") + 1], "future")
            self.assertEqual(command[command.index("-E") + 1], "excluded")
            self.assertEqual(command[command.index("--parallel") + 1], 8)
            self.assertIn("--no-tests=error", command)

    def test_ctest_partition_assigns_each_test_to_one_group(self) -> None:
        """Route snippets to the snippets shard and context contracts to the Python shard, and keep examples out."""
        names = [
            "tests-snippets-isaacsim-viewports-manager",
            "tests-python-isaacsim-viewports-manager",
            "tests-python-isaacsim-physics_engines-newton",
            "tests-isaacsim-viewports-manager",
            "tests-context-contracts",
            "tests-examples",
        ]
        expected = {
            "snippets": ["tests-snippets-isaacsim-viewports-manager"],
            "python": ["tests-python-isaacsim-viewports-manager", "tests-context-contracts"],
            "native": ["tests-python-isaacsim-physics_engines-newton", "tests-isaacsim-viewports-manager"],
        }
        inventory = json.dumps({"tests": [{"name": name} for name in names]})
        result = subprocess.CompletedProcess([], 0, stdout=inventory, stderr="")
        self.assertEqual(set(expected), build_tool._TEST_GROUPS.LIBRARY_TEST_GROUPS)
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            for group, selected in expected.items():
                with self.subTest(group=group), mock.patch.object(build_tool.subprocess, "run", return_value=result):
                    selection = build_tool._write_test_group_selection(Path("ctest"), root, "Release", group)
                    self.assertEqual(selection.read_text().splitlines(), selected)

    def test_main_default_configuration_records_test_dependencies(self) -> None:
        """Prepare CTest for a later CI job even when the build job does not run tests."""
        host = build_tool._HostPlatform("linux-x86_64", "manylinux_2_35_x86_64", "")
        with tempfile.TemporaryDirectory() as temporary_directory:
            with (
                mock.patch.object(build_tool.sys, "argv", [str(BUILD_TOOL_PATH), "--no-pull", "--generate"]),
                mock.patch.object(build_tool, "BUILD_ROOT", Path(temporary_directory)),
                mock.patch.object(build_tool, "_detect_host_platform", return_value=host),
                mock.patch.object(build_tool, "_find_build_tool", side_effect=(Path("/cmake"), Path("/ninja"))),
                mock.patch.object(
                    build_tool,
                    "_read_pixi_dependency_path",
                    side_effect=lambda variable: Path(f"/{variable.lower()}"),
                ) as read_dependency_path,
                mock.patch.object(
                    build_tool,
                    "_read_pixi_license_file",
                    return_value=Path("/selected/PIP-LICENSES.txt"),
                ),
                mock.patch.object(build_tool, "_configure") as configure,
            ):
                status = build_tool._main()

        self.assertEqual(status, 0)
        read_dependency_path.assert_any_call(build_tool.PIXI_TEST_DEPS_VARIABLE)
        self.assertEqual(configure.call_args.args[7], Path(f"/{build_tool.PIXI_TEST_DEPS_VARIABLE.lower()}"))
        self.assertEqual(configure.call_args.args[11], Path("/selected/PIP-LICENSES.txt"))

    def test_main_declares_developer_environment_only_where_it_is_staged(self) -> None:
        """Register developer-environment consumer tests only for the selection that materializes it."""
        host = build_tool._HostPlatform("linux-x86_64", "manylinux_2_35_x86_64", "")
        cases = {
            (): True,
            ("--profile", "werror"): False,
            ("--profile", "python-modules"): False,
            ("--dependency-profile", "minimum"): False,
            ("--target", "all"): False,
        }
        for options, expected in cases.items():
            with (
                self.subTest(options=options),
                tempfile.TemporaryDirectory() as temporary_directory,
                mock.patch.object(build_tool.sys, "argv", [str(BUILD_TOOL_PATH), "--no-pull", "--generate", *options]),
                mock.patch.object(build_tool, "BUILD_ROOT", Path(temporary_directory)),
                mock.patch.object(build_tool, "_detect_host_platform", return_value=host),
                mock.patch.object(build_tool, "_find_build_tool", side_effect=(Path("/cmake"), Path("/ninja"))),
                mock.patch.object(
                    build_tool,
                    "_read_pixi_dependency_path",
                    side_effect=lambda variable: Path(f"/{variable.lower()}"),
                ),
                mock.patch.object(
                    build_tool,
                    "_read_pixi_license_file",
                    return_value=Path("/selected/PIP-LICENSES.txt"),
                ),
                mock.patch.object(build_tool, "_configure") as configure,
            ):
                self.assertEqual(build_tool._main(), 0)
                self.assertIs(configure.call_args.kwargs["developer_environment"], expected)

    def test_configure_passes_developer_environment_selection(self) -> None:
        """Tell CMake whether consumer tests of the developer environment can run."""
        for enabled, value in ((True, "ON"), (False, "OFF")):
            with self.subTest(enabled=enabled), mock.patch.object(build_tool, "_run") as run:
                build_tool._configure(
                    Path("/cmake"),
                    Path("/ninja"),
                    None,
                    Path("/build"),
                    "Release",
                    build_tool._BUILD_PROFILES["cpp-library"],
                    Path("/runtime"),
                    None,
                    None,
                    None,
                    Path("/pixi"),
                    Path("/licenses"),
                    developer_environment=enabled,
                )
                self.assertIn(f"-DISAACSIM_DEVELOPER_ENVIRONMENT={value}", run.call_args.args[0])

    def test_run_tests_writes_junit_and_applies_timeout(self) -> None:
        """Request CI reporting, a timeout, and a nonempty test selection."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            build_directory = root / "build"
            build_directory.mkdir()
            (build_directory / "CTestTestfile.cmake").write_text("", encoding="utf-8")
            cmake = root / "cmake"
            ctest = root / "ctest"
            ctest.write_text("", encoding="utf-8")
            junit_output = Path("_build/test-reports/modules.xml")

            with (
                mock.patch.object(build_tool, "_require_executable", return_value=ctest),
                mock.patch.object(build_tool, "_run") as run,
            ):
                build_tool._run_tests(
                    cmake,
                    build_directory,
                    "Release",
                    junit_output,
                    900,
                    8,
                    "^tests-examples$",
                    "^tests-known-failure$",
                    test_verbose=True,
                )

        command = run.call_args.args[0]
        self.assertIn("--no-tests=error", command)
        self.assertIn("--verbose", command)
        self.assertEqual(command[command.index("--output-junit") + 1], junit_output.resolve())
        self.assertEqual(command[command.index("--timeout") + 1], 900)
        self.assertEqual(command[command.index("--parallel") + 1], 8)
        self.assertEqual(command[command.index("-R") + 1], "^tests-examples$")
        self.assertEqual(command[command.index("-E") + 1], "^tests-known-failure$")

    def test_run_tests_rejects_missing_build_tree(self) -> None:
        """Fail clearly when test-only has no configured CTest build."""
        with tempfile.TemporaryDirectory() as temporary_directory:
            with self.assertRaisesRegex(RuntimeError, "Run the matching profile build"):
                build_tool._run_tests(
                    Path(temporary_directory) / "cmake",
                    Path(temporary_directory) / "missing",
                    "Release",
                    None,
                    None,
                    None,
                    None,
                    None,
                )

    def test_only_exact_examples_selection_skips_developer_environment(self) -> None:
        """Broad selections must still restore the view needed by library tests."""
        for selection in (None, "examples", "^tests-examples$", "^tests-examples$|physics"):
            argv = [str(BUILD_TOOL_PATH), "--profile", "standard", "--no-pull", "--test-only"]
            if selection is not None:
                argv.extend(("--test-regex", selection))
            with (
                self.subTest(selection=selection),
                mock.patch.object(build_tool.sys, "argv", argv),
                mock.patch.object(
                    build_tool,
                    "_detect_host_platform",
                    return_value=build_tool._HostPlatform("linux-x86_64", "linux-x86_64", ""),
                ),
                mock.patch.object(build_tool, "_find_build_tool", return_value=Path("/cmake")),
                mock.patch.object(build_tool, "_read_pixi_dependency_path", return_value=Path("/dependencies")),
                mock.patch.object(build_tool, "_validate_artifact_state", return_value="/producer"),
                mock.patch.object(build_tool, "_relocate_cmake_metadata"),
                mock.patch.object(build_tool, "_ensure_developer_environment") as ensure,
                mock.patch.object(build_tool, "_run_tests") as run_tests,
            ):
                self.assertEqual(build_tool._main(), 0)
                self.assertEqual(ensure.call_count, int(selection != "^tests-examples$"))
                run_tests.assert_called_once()

    def test_main_test_only_skips_configure_and_build(self) -> None:
        """Restore dependencies and run CTest without rebuilding the artifact."""
        host = build_tool._HostPlatform("windows-x86_64", "windows-x86_64", ".exe")
        cmake = Path("/cmake")
        arguments = [
            str(BUILD_TOOL_PATH),
            "--profile",
            "werror",
            "--no-pull",
            "--test-only",
            "--test-timeout",
            "900",
            "--test-jobs",
            "4",
        ]
        with (
            mock.patch.object(build_tool.sys, "argv", arguments),
            mock.patch.object(build_tool, "_detect_host_platform", return_value=host),
            mock.patch.object(build_tool, "_pull_dependencies"),
            mock.patch.object(build_tool, "_find_build_tool", side_effect=(cmake, Path("/ninja"))),
            mock.patch.object(build_tool, "_read_pixi_dependency_path", return_value=Path("/dependencies")),
            mock.patch.object(build_tool, "ensure_windows_msvc_environment") as ensure_msvc,
            mock.patch.object(
                build_tool,
                "_validate_artifact_state",
                return_value=build_tool.REPOSITORY_ROOT.as_posix(),
            ) as validate_state,
            mock.patch.object(build_tool, "_relocate_cmake_metadata") as relocate_metadata,
            mock.patch.object(build_tool, "_configure") as configure,
            mock.patch.object(build_tool, "_build") as build,
            mock.patch.object(build_tool, "_run_tests") as run_tests,
        ):
            status = build_tool._main()

        self.assertEqual(status, 0)
        ensure_msvc.assert_called_once_with(require_debug_runtime=False)
        validate_state.assert_called_once_with(
            build_tool.BUILD_ROOT / "isaacsim-libraries-werror",
            configuration="Release",
            profile="werror",
            dependency_profile="locked",
        )
        configure.assert_not_called()
        build.assert_not_called()
        relocate_metadata.assert_called_once_with(
            build_tool.BUILD_ROOT / "isaacsim-libraries-werror",
            build_tool.REPOSITORY_ROOT.as_posix(),
            build_tool.REPOSITORY_ROOT,
        )
        run_tests.assert_called_once_with(
            cmake,
            build_tool.BUILD_ROOT / "isaacsim-libraries-werror",
            "Release",
            None,
            900,
            4,
            None,
            None,
            test_verbose=False,
        )

    def test_main_restore_only_relocates_without_configure_build_or_tests(self) -> None:
        """Retarget a CI build tree for tools such as clang-tidy without running CTest."""
        host = build_tool._HostPlatform("linux-x86_64", "linux-x86_64", "")
        build_directory = build_tool.BUILD_ROOT / "isaacsim-libraries-release"
        with (
            mock.patch.object(build_tool.sys, "argv", [str(BUILD_TOOL_PATH), "-r", "--no-pull", "--restore-only"]),
            mock.patch.object(build_tool, "_detect_host_platform", return_value=host),
            mock.patch.object(build_tool, "_pull_dependencies") as pull_dependencies,
            mock.patch.object(build_tool, "_find_build_tool", side_effect=(Path("/cmake"), Path("/ninja"))),
            mock.patch.object(build_tool, "_read_pixi_dependency_path", return_value=Path("/dependencies")),
            mock.patch.object(build_tool, "_validate_artifact_state", return_value="/producer") as validate_state,
            mock.patch.object(build_tool, "_relocate_cmake_metadata") as relocate_metadata,
            mock.patch.object(build_tool, "_ensure_developer_environment") as ensure_developer_environment,
            mock.patch.object(build_tool, "_configure") as configure,
            mock.patch.object(build_tool, "_build") as build,
            mock.patch.object(build_tool, "_run_tests") as run_tests,
        ):
            status = build_tool._main()

        self.assertEqual(status, 0)
        pull_dependencies.assert_not_called()
        validate_state.assert_called_once_with(
            build_directory, configuration="Release", profile="standard", dependency_profile="locked"
        )
        relocate_metadata.assert_called_once_with(build_directory, "/producer", build_tool.REPOSITORY_ROOT)
        ensure_developer_environment.assert_not_called()
        configure.assert_not_called()
        build.assert_not_called()
        run_tests.assert_not_called()


class WheelBuildTests(unittest.TestCase):
    """Test wheel command construction."""

    def test_main_routes_wheel_artifact_directories(self) -> None:
        """Select configuration-specific defaults while preserving an explicit CLI override."""
        host = build_tool._HostPlatform("linux-x86_64", "manylinux_2_35_x86_64", "")
        with tempfile.TemporaryDirectory() as temporary_directory:
            temporary_root = Path(temporary_directory).resolve()
            artifact_root = temporary_root / "isaacsim-libraries-artifacts"
            cases = (
                ([], "Release", artifact_root / "release"),
                (["--debug"], "Debug", artifact_root / "debug"),
                (
                    ["--rebuild", "--skip-developer-environment", "--wheel-jobs", "2"],
                    "Release",
                    artifact_root / "release",
                ),
                (["--output-dir", str(temporary_root / "custom")], "Release", temporary_root / "custom"),
            )
            for extra_arguments, configuration, expected_output in cases:
                with self.subTest(arguments=extra_arguments):
                    arguments = [
                        str(BUILD_TOOL_PATH),
                        "--wheel",
                        "--group",
                        "isaacsim_common",
                        "--no-pull",
                        *extra_arguments,
                    ]
                    with (
                        mock.patch.object(build_tool.sys, "argv", arguments),
                        mock.patch.object(build_tool, "BUILD_ROOT", temporary_root),
                        mock.patch.object(build_tool, "LIBRARY_ARTIFACT_ROOT", artifact_root),
                        mock.patch.object(build_tool, "_detect_host_platform", return_value=host),
                        mock.patch.object(
                            build_tool,
                            "_find_build_tool",
                            side_effect=(Path("/cmake"), Path("/ninja")),
                        ),
                        mock.patch.object(
                            build_tool,
                            "_read_pixi_dependency_path",
                            side_effect=lambda variable: Path(f"/{variable.lower()}"),
                        ),
                        mock.patch.object(
                            build_tool,
                            "_read_pixi_license_file",
                            return_value=Path("/selected/PIP-LICENSES.txt"),
                        ),
                        mock.patch.object(build_tool, "_configure"),
                        mock.patch.object(build_tool, "_build"),
                        mock.patch.object(
                            build_tool, "_materialize_developer_environment", return_value=("local",)
                        ) as stage,
                        mock.patch.object(
                            build_tool, "_read_developer_environment_components", return_value=("deferred",)
                        ),
                        mock.patch.object(build_tool, "_write_artifact_state") as write_state,
                        mock.patch.object(build_tool, "_build_wheels") as build_wheels,
                    ):
                        status = build_tool._main()

                self.assertEqual(status, 0)
                build_wheels.assert_called_once()
                deferred = "--skip-developer-environment" in extra_arguments
                metrics_path = (
                    temporary_root / f"isaacsim-libraries-{configuration.lower()}" / "source-build-metrics.json"
                )
                self.assertEqual(json.loads(metrics_path.read_text())["developer_environment_skipped"], deferred)
                self.assertEqual(stage.call_count, 0 if deferred else 1)
                self.assertEqual(
                    write_state.call_args.kwargs["developer_environment_components"],
                    ("deferred",) if deferred else ("local",),
                )
                self.assertEqual(
                    build_wheels.call_args.kwargs["jobs"], 2 if "--wheel-jobs" in extra_arguments else None
                )
                self.assertEqual(build_wheels.call_args.args[3], configuration)
                self.assertEqual(build_wheels.call_args.args[5].resolve(), expected_output.resolve())

    def test_build_wheels_uses_default_output_directory(self) -> None:
        """Publish wheels outside the source tree by default."""
        with mock.patch.object(build_tool, "_run") as run:
            with mock.patch.dict(os.environ, {}, clear=True):
                build_tool._build_wheels(
                    Path("/cmake"),
                    Path("/python"),
                    Path("/build"),
                    "Release",
                    ("isaacsim_common",),
                    None,
                    Path("/python-build"),
                    {"isaacsim_robot_schema": "usd2511"},
                    jobs=2,
                )

        command = run.call_args.args[0]
        output_index = command.index("--output-dir")
        self.assertEqual(command[output_index + 1], build_tool.LIBRARY_ARTIFACT_ROOT / "release")
        dependency_index = command.index("--build-deps-dir")
        self.assertEqual(command[dependency_index + 1], Path("/python-build"))
        self.assertEqual(run.call_args.kwargs["environment"], {"PYTHONPATH": str(Path("/python-build"))})
        self.assertIn("isaacsim_robot_schema=usd2511", command)
        self.assertEqual(command[command.index("--jobs") + 1], 2)


if __name__ == "__main__":
    unittest.main()
