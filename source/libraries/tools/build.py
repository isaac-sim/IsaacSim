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

"""Build and test the standalone libraries under ``source/libraries``."""

from __future__ import annotations

import argparse
import datetime
import hashlib
import importlib.util
import json
import locale
import lzma
import os
import platform
import re
import shutil
import stat
import subprocess
import sys
import sysconfig
import tarfile
import tempfile
import time
import xml.etree.ElementTree as element_tree
from collections.abc import Iterator, Sequence
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path

LIBRARIES_DIRECTORY = Path(__file__).resolve().parents[1]
_BUILD_RESOURCES_PATH = LIBRARIES_DIRECTORY / "build_resources.py"
_BUILD_RESOURCES_SPEC = importlib.util.spec_from_file_location("isaacsim_build_resources", _BUILD_RESOURCES_PATH)
if _BUILD_RESOURCES_SPEC is None or _BUILD_RESOURCES_SPEC.loader is None:
    raise RuntimeError(f"Cannot load build resources from {_BUILD_RESOURCES_PATH}")
_BUILD_RESOURCES = importlib.util.module_from_spec(_BUILD_RESOURCES_SPEC)
_BUILD_RESOURCES_SPEC.loader.exec_module(_BUILD_RESOURCES)

REPOSITORY_ROOT = LIBRARIES_DIRECTORY.parents[1]
_TEST_GROUPS_SPEC = importlib.util.spec_from_file_location(
    "isaacsim_library_test_groups", REPOSITORY_ROOT / "tools" / "library_test_groups.py"
)
if _TEST_GROUPS_SPEC is None or _TEST_GROUPS_SPEC.loader is None:
    raise RuntimeError("Cannot load library test groups")
_TEST_GROUPS = importlib.util.module_from_spec(_TEST_GROUPS_SPEC)
_TEST_GROUPS_SPEC.loader.exec_module(_TEST_GROUPS)
_WINDOWS_DIAGNOSTICS_SPEC = importlib.util.spec_from_file_location(
    "isaacsim_windows_diagnostics", LIBRARIES_DIRECTORY / "windows_diagnostics.py"
)
if _WINDOWS_DIAGNOSTICS_SPEC is None or _WINDOWS_DIAGNOSTICS_SPEC.loader is None:
    raise RuntimeError("Cannot load Windows build diagnostics")
_WINDOWS_DIAGNOSTICS = importlib.util.module_from_spec(_WINDOWS_DIAGNOSTICS_SPEC)
_WINDOWS_DIAGNOSTICS_SPEC.loader.exec_module(_WINDOWS_DIAGNOSTICS)
BUILD_ROOT = REPOSITORY_ROOT / "_build"
LIBRARY_ARTIFACT_ROOT = BUILD_ROOT / "isaacsim-libraries-artifacts"
WINDOWS_TOOLCHAIN_DIRECTORY = BUILD_ROOT / "host-deps"
DEPENDENCY_MANIFEST = REPOSITORY_ROOT / "deps" / "isaacsim-libraries.packman.xml"
_DISTRIBUTION_NAME_PATTERN = re.compile(r"^[a-z][a-z0-9_]*$")
PIXI_BUILD_PREFIX_VARIABLE = "ISAACSIM_PIXI_BUILD_PREFIX"
PIXI_NATIVE_RUNTIME_DEPS_VARIABLE = "ISAACSIM_PIXI_NATIVE_RUNTIME_DEPS"
PIXI_RUNTIME_DEPS_VARIABLE = "ISAACSIM_PIXI_RUNTIME_DEPS"
PIXI_SCHEMA_BUILD_DEPS_VARIABLE = "ISAACSIM_PIXI_SCHEMA_BUILD_DEPS"
PIXI_TEST_DEPS_VARIABLE = "ISAACSIM_PIXI_TEST_DEPS"
PIXI_WHEEL_BUILD_DEPS_VARIABLE = "ISAACSIM_PIXI_WHEEL_BUILD_DEPS"
PIXI_LICENSE_FILE_VARIABLE = "ISAACSIM_PIXI_LICENSE_FILE"
WINDOWS_DEBUG_RUNTIME_PATH_VARIABLE = "ISAACSIM_WINDOWS_DEBUG_RUNTIME_PATH"
_PACKAGED_WINDOWS_TOOLCHAIN_ENVIRONMENT_VARIABLES = (
    "DevEnvDir",
    "ExtensionSdkDir",
    "INCLUDE",
    "LIB",
    "LIBPATH",
    "UCRTVersion",
    "UniversalCRTSdkDir",
    "VCIDEInstallDir",
    "VCINSTALLDIR",
    "VCToolsInstallDir",
    "VCToolsRedistDir",
    "VCToolsVersion",
    "VisualStudioVersion",
    "VSCMD_ARG_app_plat",
    "VSCMD_ARG_HOST_ARCH",
    "VSCMD_ARG_TGT_ARCH",
    "VSCMD_VER",
    "VSINSTALLDIR",
    "WindowsLibPath",
    "WindowsSdkBinPath",
    "WindowsSdkDir",
    "WindowsSDKLibVersion",
    "WindowsSDKVersion",
    "__VSCMD_PREINIT_PATH",
)
ARTIFACT_STATE_FILE = "artifact-state.json"
CONFIGURE_CONTEXT_FILE = "configure-context.json"
DEVELOPER_ENVIRONMENT_DIRECTORY = "developer-environment"
DEVELOPER_ENVIRONMENT_STATE_FILE = "developer-environment-state.json"
DEVELOPER_ENVIRONMENT_LOCK_SUFFIX = "developer-environment.lock"
DEVELOPER_ENVIRONMENT_SURFACES = ("runtime", "development", "python")
SDK_ARCHIVE_MAX_MEMBERS = 100_000
SDK_ARCHIVE_MAX_BYTES = 16 * 1024**3
SOURCE_BUILD_METRICS_FILE = "source-build-metrics.json"
ARTIFACT_INPUT_PATHS = (
    Path("pixi.toml"),
    Path("pixi.lock"),
    Path("deps/recipes/cumotion/recipe.yaml"),
    Path("deps/recipes/cumotion/install.py"),
    Path("deps/recipes/doctest/recipe.yaml"),
    Path("deps/isaacsim-libraries.packman.xml"),
    Path("source/cli/core/pixi-bootstrap.json"),
    Path("source/cli/core/pixi_bootstrap.py"),
    Path("tools/pixi_licenses.py"),
    Path("tools/pixi_run.py"),
    Path("source/libraries/windows_diagnostics.py"),
    Path("tools/prepare_ovrtx_schemas.py"),
)


@dataclass(frozen=True)
class _HostPlatform:
    """Describe the supported host and its Packman selector."""

    name: str
    packman_platform: str
    executable_suffix: str


@dataclass(frozen=True)
class _BuildProfile:
    """CMake feature selection for one supported library build shape."""

    testing_enabled: bool
    python_enabled: bool
    bindings_enabled: bool
    warnings_as_errors: bool = False


def _directory_storage(path: Path) -> dict[str, int]:
    """Measure unique regular files in a directory tree.

    Args:
        path: Directory to measure.

    Returns:
        Logical size, allocated disk size, and unique file count.
    """
    logical_size = 0
    disk_size = 0
    file_count = 0
    seen_files: set[tuple[int, int]] = set()
    for candidate in path.rglob("*"):
        if not candidate.is_file() or candidate.is_symlink():
            continue
        stat = candidate.stat()
        identity = (stat.st_dev, stat.st_ino)
        if identity in seen_files:
            continue
        seen_files.add(identity)
        logical_size += stat.st_size
        disk_size += getattr(stat, "st_blocks", 0) * 512 or stat.st_size
        file_count += 1
    return {
        "logical_size_bytes": logical_size,
        "disk_size_bytes": disk_size,
        "file_count": file_count,
    }


_BUILD_PROFILES = {
    "standard": _BuildProfile(True, True, True),
    "cpp-tests": _BuildProfile(True, False, False),
    "python-modules": _BuildProfile(True, True, False),
    "cpp-library": _BuildProfile(False, False, False),
    "werror": _BuildProfile(True, True, True, True),
}


def _prepend_windows_environment_paths(name: str, paths: Sequence[Path]) -> None:
    """Prepend deterministic toolchain paths to one Windows environment variable.

    Args:
        name: Name of the item.
        paths: Paths values.
    """
    values = [str(path) for path in paths]
    existing = os.environ.get(name)
    if existing:
        values.append(existing)
    os.environ[name] = ";".join(values)


def _activate_packaged_windows_sdk(sdk_root: Path) -> None:
    """Activate the flat Packman Windows SDK layout for an x64 Ninja build.

    Args:
        sdk_root: SDK root directory.

    Raises:
        RuntimeError: The packaged Windows SDK has an unsupported include layout or is missing required paths.
    """
    include_root = sdk_root / "include"
    library_root = sdk_root / "lib"
    binary_root = sdk_root / "bin"
    if not (include_root / "ucrt").is_dir():
        versions = sorted(path for path in include_root.glob("10.*") if path.is_dir())
        if len(versions) != 1:
            raise RuntimeError(f"Packaged Windows SDK has an unsupported include layout: {sdk_root}")
        version = versions[0].name
        include_root = versions[0]
        library_root /= version
        binary_root /= version

    include_paths = (
        include_root / "ucrt",
        include_root / "um",
        include_root / "shared",
    )
    library_paths = (library_root / "ucrt" / "x64", library_root / "um" / "x64")
    binary_path = binary_root / "x64"
    required_paths = (
        *include_paths,
        *library_paths,
        library_root / "um" / "x64" / "kernel32.lib",
        binary_path / "rc.exe",
        binary_path / "mt.exe",
    )
    missing = [str(path) for path in required_paths if not path.exists()]
    if missing:
        raise RuntimeError(f"Packaged Windows SDK is incomplete; missing: {', '.join(missing)}")

    _prepend_windows_environment_paths("PATH", (binary_path,))
    _prepend_windows_environment_paths("INCLUDE", include_paths)
    _prepend_windows_environment_paths("LIB", library_paths)
    os.environ["WindowsSdkDir"] = f"{sdk_root}\\"


def _has_packaged_windows_sdk(sdk_root: Path) -> bool:
    """Return whether a dependency root contains the SDK development files.

    Args:
        sdk_root: SDK root directory.

    Returns:
        The resulting value.
    """
    return (sdk_root / "include").is_dir() and (sdk_root / "lib").is_dir()


def _parse_windows_environment(output: str, base_environment: dict[str, str]) -> dict[str, str]:
    """Apply ``set`` output to an environment while honoring case-insensitive variable names.

    Args:
        output: Output buffer to populate.
        base_environment: Base process environment.

    Returns:
        The resulting value.
    """
    environment = base_environment.copy()
    names = {name.casefold(): name for name in environment}
    for line in output.split("\n"):
        name, separator, value = line.removesuffix("\r").partition("=")
        if not separator or not name:
            continue
        previous_name = names.get(name.casefold())
        target_name = previous_name if previous_name is not None else name
        environment[target_name] = value
        names[name.casefold()] = target_name
    return environment


def _windows_environment_value(environment: dict[str, str], variable: str) -> str:
    """Return a value from a case-insensitive Windows environment mapping.

    Args:
        environment: Process environment variables.
        variable: Environment variable name.

    Returns:
        The resulting value.
    """
    variable = variable.casefold()
    return next(
        (value for name, value in environment.items() if name.casefold() == variable),
        "",
    )


def activate_packaged_windows_debug_runtime(toolchain_root: Path, sdk_root: Path) -> None:
    """Expose the non-redistributable MSVC and Windows SDK Debug runtimes.

    Args:
        toolchain_root: Toolchain root directory.
        sdk_root: SDK root directory.

    Raises:
        RuntimeError: The packaged MSVC Debug CRT or Windows SDK Debug UCRT is missing.
    """
    msvc_runtime_directories = tuple(
        sorted(toolchain_root.glob("VC/Redist/MSVC/*/debug_nonredist/x64/Microsoft.VC*.DebugCRT"))
    )
    if not msvc_runtime_directories:
        raise RuntimeError(f"Packaged MSVC Debug CRT is missing below: {toolchain_root}")
    sdk_runtime_directories = tuple(sorted({path.parent for path in sdk_root.rglob("ucrtbased.dll")}))
    if not sdk_runtime_directories:
        raise RuntimeError(f"Packaged Windows SDK Debug UCRT is missing below: {sdk_root}")
    runtime_directories = (*msvc_runtime_directories, *sdk_runtime_directories)
    print(f"Using packaged Windows Debug runtime directories: {', '.join(map(str, runtime_directories))}")
    _prepend_windows_environment_paths("PATH", runtime_directories)
    os.environ[WINDOWS_DEBUG_RUNTIME_PATH_VARIABLE] = os.pathsep.join(map(str, runtime_directories))


def _detect_host_platform() -> _HostPlatform:
    """Return the supported platform corresponding to the current host.

    Returns:
        The resulting value.

    Raises:
        RuntimeError: If the operating system or processor architecture is unsupported.
    """
    machine = platform.machine().lower()
    if sys.platform == "win32" and machine in {"amd64", "x86_64"}:
        return _HostPlatform("windows-x86_64", "windows-x86_64", ".exe")
    if sys.platform.startswith("linux") and machine in {"amd64", "x86_64"}:
        return _HostPlatform("linux-x86_64", "manylinux_2_35_x86_64", "")
    if sys.platform.startswith("linux") and machine in {"aarch64", "arm64"}:
        return _HostPlatform("linux-aarch64", "manylinux_2_35_aarch64", "")
    raise RuntimeError(f"Unsupported library build host: {sys.platform}/{machine}")


def ensure_windows_msvc_environment(*, require_debug_runtime: bool = False) -> Path | None:
    """Initialize the x64 MSVC environment and return its C/C++ compiler.

    Args:
        require_debug_runtime: Whether to expose the packaged Debug CRT and UCRT DLL directories.

    Returns:
        The ``cl.exe`` path on Windows, through the checkout junction for packaged MSVC, or ``None`` on other hosts.

    Raises:
        RuntimeError: If the supported x64 C++ toolchain cannot be located or initialized.
    """
    if sys.platform != "win32":
        return None

    packaged_installation = WINDOWS_TOOLCHAIN_DIRECTORY / "msvc"
    packaged_sdk = WINDOWS_TOOLCHAIN_DIRECTORY / "winsdk"
    packaged_vsdevcmd = packaged_installation / "Common7" / "Tools" / "VsDevCmd.bat"
    original_environment = os.environ.copy()
    _WINDOWS_DIAGNOSTICS.log_windows_diagnostics(
        REPOSITORY_ROOT,
        "msvc-discovery",
        original_environment,
        context={"packaged_installation": str(packaged_installation), "packaged_sdk": str(packaged_sdk)},
    )
    ambient_compiler = shutil.which("cl.exe")
    ambient_environment_ready = all(
        _windows_environment_value(original_environment, name) for name in ("INCLUDE", "LIB")
    )
    use_packaged_toolchain = packaged_vsdevcmd.is_file() and _has_packaged_windows_sdk(packaged_sdk)
    if use_packaged_toolchain:
        installation_path = packaged_installation
    else:
        if ambient_compiler is not None and ambient_environment_ready:
            _WINDOWS_DIAGNOSTICS.log_windows_diagnostics(
                REPOSITORY_ROOT,
                "msvc-selected",
                original_environment,
                context={"compiler": str(ambient_compiler), "packaged": False, "reused": True},
            )
            return Path(ambient_compiler).resolve()

        installer_root = Path(os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)"))
        vswhere = installer_root / "Microsoft Visual Studio" / "Installer" / "vswhere.exe"
        if not vswhere.is_file():
            raise RuntimeError(f"Visual Studio locator is missing: {vswhere}")
        completed = subprocess.run(
            [
                str(vswhere),
                "-latest",
                "-version",
                "[17.0,18.0)",
                "-products",
                "*",
                "-requires",
                "Microsoft.VisualStudio.Component.VC.Tools.x86.x64",
                "-property",
                "installationPath",
            ],
            cwd=REPOSITORY_ROOT,
            capture_output=True,
            text=True,
            check=True,
        )
        installation_path = completed.stdout.strip()
        if not installation_path:
            raise RuntimeError("Visual Studio 2022 with the x64 C++ toolchain is not installed")

    vsdevcmd = Path(installation_path) / "Common7" / "Tools" / "VsDevCmd.bat"
    if not vsdevcmd.is_file():
        raise RuntimeError(f"Visual Studio developer command file is missing: {vsdevcmd}")

    # The Packman toolchain omits optional IDE components whose initialization scripts may return nonzero.
    # Emit the environment regardless; the compiler lookup below validates whether the required C++ setup succeeded.
    activation_environment = original_environment
    if use_packaged_toolchain:
        scrubbed_names = {name.casefold() for name in _PACKAGED_WINDOWS_TOOLCHAIN_ENVIRONMENT_VARIABLES}
        activation_environment = {
            name: value for name, value in original_environment.items() if name.casefold() not in scrubbed_names
        }
    # CMD's /u writes the SET dump in UTF-16LE, preserving paths beyond the active code page.
    completed = subprocess.run(
        f'cmd.exe /d /u /c call "{vsdevcmd}" -arch=x64 -host_arch=x64 -no_logo >nul & set',
        cwd=REPOSITORY_ROOT,
        env=activation_environment,
        capture_output=True,
        check=False,
    )
    environment = _parse_windows_environment(
        completed.stdout.decode("utf-16-le", errors="surrogatepass"), activation_environment
    )
    # CMD and external tools can mix Unicode and local-code-page output on stderr. Keep mixed
    # diagnostics out of the text log so decoding cannot obscure values before redaction.
    if b"\x00" in completed.stderr:
        stderr = f"<{len(completed.stderr)} bytes of non-text diagnostics>"
    else:
        stderr = completed.stderr.decode(locale.getpreferredencoding(False), errors="replace")
    _WINDOWS_DIAGNOSTICS.log_windows_diagnostics(
        REPOSITORY_ROOT,
        "msvc-activation",
        environment,
        inherited=original_environment,
        context={
            "script": str(vsdevcmd),
            "packaged": use_packaged_toolchain,
            "returncode": completed.returncode,
            "stderr": stderr,
        },
        force=completed.returncode != 0,
    )
    compiler = shutil.which("cl.exe", path=_windows_environment_value(environment, "PATH"))
    if use_packaged_toolchain and compiler is not None:
        resolved_compiler = Path(compiler).resolve()
        has_compiler_paths = all(_windows_environment_value(environment, name) for name in ("INCLUDE", "LIB"))
        if not resolved_compiler.is_relative_to(packaged_installation.resolve()) or not has_compiler_paths:
            compiler = None

    if compiler is None:
        _WINDOWS_DIAGNOSTICS.log_windows_diagnostics(
            REPOSITORY_ROOT,
            "msvc-unusable",
            environment,
            inherited=original_environment,
            context={"script": str(vsdevcmd), "returncode": completed.returncode, "stderr": stderr},
            force=True,
        )
        if use_packaged_toolchain and ambient_compiler is not None and ambient_environment_ready:
            resolved_compiler = Path(ambient_compiler).resolve()
            print(
                f"Packaged MSVC initialization returned {completed.returncode} without a usable compiler; "
                f"using the active MSVC compiler: {resolved_compiler}"
            )
            if require_debug_runtime:
                activate_packaged_windows_debug_runtime(packaged_installation, packaged_sdk)
            return resolved_compiler
        raise RuntimeError(
            f"{vsdevcmd} did not provide an x64 MSVC compiler environment "
            f"(initialization exit code: {completed.returncode})"
        )

    resolved_compiler = Path(compiler).resolve()
    if use_packaged_toolchain:
        # Keep the compiler path under the checkout so restored CMake metadata can relocate it.
        resolved_compiler = packaged_installation / resolved_compiler.relative_to(packaged_installation.resolve())
    if completed.returncode:
        print(
            f"MSVC initialization returned {completed.returncode}; "
            f"continuing with the validated compiler: {resolved_compiler}"
        )

    try:
        os.environ.clear()
        os.environ.update(environment)
        if use_packaged_toolchain:
            _activate_packaged_windows_sdk(packaged_sdk)
        if require_debug_runtime and packaged_vsdevcmd.is_file():
            activate_packaged_windows_debug_runtime(packaged_installation, packaged_sdk)
        _WINDOWS_DIAGNOSTICS.log_windows_diagnostics(
            REPOSITORY_ROOT,
            "msvc-selected",
            os.environ,
            inherited=original_environment,
            context={"compiler": str(resolved_compiler), "packaged": use_packaged_toolchain},
        )
    except Exception:
        os.environ.clear()
        os.environ.update(original_environment)
        raise
    return resolved_compiler


def _run(
    command: Sequence[object],
    *,
    environment: dict[str, str | None] | None = None,
    quiet: bool = False,
) -> None:
    """Run a command from the repository root and stop on failure.

    Args:
        command: Command and arguments to execute.
        environment: Environment variables to add, replace, or remove when set to ``None``.
        quiet: Whether to emit command output only after a failure.

    Raises:
        RuntimeError: ``quiet`` is set and the command exits with a nonzero status.
    """
    command_strings = [str(value) for value in command]
    print(f"+ {subprocess.list2cmdline(command_strings)}", flush=True)
    merged_environment = os.environ.copy()
    if environment:
        for name, value in environment.items():
            if value is None:
                merged_environment.pop(name, None)
            else:
                merged_environment[name] = value
    if not quiet:
        subprocess.run(command_strings, cwd=REPOSITORY_ROOT, env=merged_environment, check=True)
        return
    result = subprocess.run(
        command_strings,
        cwd=REPOSITORY_ROOT,
        env=merged_environment,
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        raise RuntimeError(
            f"Command failed with exit code {result.returncode}: {subprocess.list2cmdline(command_strings)}\n"
            f"{result.stdout}{result.stderr}"
        )


def _pull_dependencies(host: _HostPlatform) -> None:
    """Pull the platform's library dependencies through Packman.

    Args:
        host: Host platform selection.
    """
    packman = REPOSITORY_ROOT / "tools" / "packman" / ("packman.cmd" if sys.platform == "win32" else "packman")
    _run(
        [
            packman,
            "pull",
            DEPENDENCY_MANIFEST,
            "-p",
            host.packman_platform,
            "-t",
            f"platform_target_abi={host.packman_platform}",
        ],
        environment={"LD_LIBRARY_PATH": None},
    )


def _find_build_tool(prefix: Path, host: _HostPlatform, name: str) -> Path:
    """Return one pinned executable from the Pixi build-driver prefix.

    Args:
        prefix: Installed Pixi build-driver environment.
        host: Host platform selection.
        name: Executable base name.

    Returns:
        The resulting value.

    Raises:
        RuntimeError: If the locked environment does not contain the tool.
    """
    executable_name = f"{name}{host.executable_suffix}"
    candidates = (
        (prefix / "Library" / "bin" / executable_name, prefix / executable_name)
        if host.name == "windows-x86_64"
        else (prefix / "bin" / executable_name,)
    )
    for path in candidates:
        if path.is_file():
            return _require_executable(path, f"Pinned {name}")
    raise RuntimeError(f"Pinned {name} is missing from the Pixi build-driver environment: {prefix}")


def _require_executable(path: Path, description: str) -> Path:
    """Validate an executable supplied by a locked Pixi environment.

    Args:
        path: Executable file to validate.
        description: Human-readable executable identity for diagnostics.

    Returns:
        The validated path.

    Raises:
        RuntimeError: If the path is missing or is not executable.
    """
    if not path.is_file():
        raise RuntimeError(f"{description} is missing: {path}")
    if sys.platform != "win32" and not os.access(path, os.X_OK):
        raise RuntimeError(f"{description} is not executable: {path}")
    return path


def _read_pixi_dependency_path(variable: str) -> Path:
    """Read and validate one required dependency path selected by the Pixi launcher.

    Args:
        variable: Environment variable containing the dependency path.

    Returns:
        Validated dependency directory.

    Raises:
        RuntimeError: If the path is absent or is not a directory.
    """
    value = os.environ.get(variable)
    if not value:
        raise RuntimeError(f"Pixi launcher did not provide {variable}")
    path = Path(value).resolve()
    if not path.is_dir():
        raise RuntimeError(f"Pixi dependency directory is missing for {variable}: {path}")
    return path


def _read_pixi_license_file() -> Path:
    """Read and validate the aggregate selected by the Pixi launcher.

    Returns:
        The resulting value.

    Raises:
        RuntimeError: The Pixi launcher did not provide the license file, or the license aggregate is missing or
            empty.
    """
    value = os.environ.get(PIXI_LICENSE_FILE_VARIABLE)
    if not value:
        raise RuntimeError(f"Pixi launcher did not provide {PIXI_LICENSE_FILE_VARIABLE}")
    path = Path(value).resolve()
    if not path.is_file() or not path.read_bytes().strip():
        raise RuntimeError(f"Pixi license aggregate is missing or empty: {path}")
    return path


def _file_digest(path: Path) -> str:
    """Return the SHA-256 digest of a required build input.

    Args:
        path: Filesystem path to process.

    Returns:
        The resulting value.
    """
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _source_tree_digest(root: Path) -> str:
    """Fingerprint authored library sources while ignoring generated output.

    Args:
        root: Root directory to process.

    Returns:
        The resulting value.
    """
    excluded = frozenset({"__pycache__", ".mypy_cache", ".pytest_cache", ".ruff_cache", "dist"})
    digest = hashlib.sha256()
    for path in sorted(root.rglob("*")):
        relative = path.relative_to(root)
        if any(part in excluded for part in relative.parts) or not path.is_file():
            continue
        digest.update(relative.as_posix().encode())
        digest.update(b"\0")
        with path.open("rb") as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(chunk)
    return digest.hexdigest()


def _write_json_atomically(path: Path, document: dict[str, object]) -> None:
    """Publish one state document atomically after its operation succeeds.

    Args:
        path: Filesystem path to process.
        document: Parsed TOML document.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary_name = tempfile.mkstemp(prefix=f".{path.name}-", dir=path.parent)
    temporary = Path(temporary_name)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8", newline="\n") as output:
            json.dump(document, output, indent=2, sort_keys=True)
            output.write("\n")
            output.flush()
            os.fsync(output.fileno())
        os.replace(temporary, path)
    except Exception:
        temporary.unlink(missing_ok=True)
        raise


def _configure_context(environment: dict[str, str] | None = None) -> dict[str, object]:
    """Describe the environment whose system paths CMake may cache.

    Args:
        environment: Environment to inspect, or None to inspect the current process environment.

    Returns:
        Stable description of the CMake execution environment.
    """
    effective_environment = os.environ if environment is None else environment
    return {
        "schema_version": 1,
        "execution_environment": ("linbuild" if "LINBUILD_EMBEDDED" in effective_environment else "host"),
        "platform": sys.platform,
        "machine": platform.machine().lower(),
        "linux_toolchain": (
            effective_environment.get("ISAACSIM_PIXI_BUILD_PREFIX") if sys.platform == "linux" else None
        ),
        "linux_toolchain_lock": (_file_digest(REPOSITORY_ROOT / "pixi.lock") if sys.platform == "linux" else None),
    }


def _configuration_refresh_reason(build_directory: Path, context: dict[str, object]) -> str | None:
    """Return why an existing CMake cache must be regenerated.

    Args:
        build_directory: CMake binary directory to inspect.
        context: Current CMake execution-environment description.

    Returns:
        Reason to refresh the cache, or None when the existing cache remains valid.
    """
    cache = build_directory / "CMakeCache.txt"
    if not cache.is_file():
        return None

    context_path = build_directory / CONFIGURE_CONTEXT_FILE
    try:
        recorded_context = json.loads(context_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return "its execution environment was not recorded"
    if recorded_context != context:
        return "the execution environment changed"

    missing_paths: list[str] = []
    for line in cache.read_text(encoding="utf-8", errors="replace").splitlines():
        key_and_type, separator, value = line.partition("=")
        if not separator or not key_and_type.endswith(":FILEPATH") or value.endswith("-NOTFOUND"):
            continue
        if Path(value).is_absolute() and not Path(value).exists():
            missing_paths.append(value)
    if missing_paths:
        return f"a cached dependency is missing: {missing_paths[0]}"
    return None


def _artifact_state_inputs(
    *,
    configuration: str,
    profile: str,
    dependency_profile: str,
    repository_root: Path = REPOSITORY_ROOT,
    libraries_directory: Path = LIBRARIES_DIRECTORY,
) -> dict[str, object]:
    """Return the current immutable inputs for one build selection.

    Args:
        configuration: Build configuration name.
        profile: Build feature profile.
        dependency_profile: Dependency version profile.
        repository_root: Repository root directory.
        libraries_directory: Directory containing the libraries.

    Returns:
        The resulting value.
    """
    inputs = {path.as_posix(): _file_digest(repository_root / path) for path in ARTIFACT_INPUT_PATHS}
    return {
        "schema_version": 1,
        "configuration": configuration,
        "profile": profile,
        "dependency_profile": dependency_profile,
        "inputs": inputs,
        "source_digest": _source_tree_digest(libraries_directory),
    }


def _write_artifact_state(
    build_directory: Path,
    *,
    configuration: str,
    profile: str,
    dependency_profile: str,
    target: str | None,
    developer_environment_components: tuple[str, ...] | None = None,
) -> None:
    """Record current inputs only after the native build succeeds.

    Args:
        build_directory: Directory containing the CMake build.
        configuration: Build configuration name.
        profile: Build feature profile.
        dependency_profile: Dependency version profile.
        target: Optional CMake target to build.
        developer_environment_components: Components staged or declared for deferred developer installation.
    """
    _write_json_atomically(
        build_directory / ARTIFACT_STATE_FILE,
        {
            **_artifact_state_inputs(
                configuration=configuration,
                profile=profile,
                dependency_profile=dependency_profile,
            ),
            "repository_root": REPOSITORY_ROOT.as_posix(),
            "targets": [target] if target is not None else ["all"],
            "developer_environment": (
                {
                    "path": DEVELOPER_ENVIRONMENT_DIRECTORY,
                    "components": list(developer_environment_components),
                }
                if developer_environment_components is not None
                else None
            ),
            "completed_at": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        },
    )


def _read_developer_environment_components(build_directory: Path) -> tuple[str, ...]:
    """Read every complete package's runtime, development, and Python components.

    Args:
        build_directory: Directory containing the CMake build.

    Returns:
        The resulting value.

    Raises:
        RuntimeError: The developer environment has no package manifests, or a manifest is unreadable, incomplete, or
            lacks the requested component.
    """
    package_directory = build_directory / "packages"
    manifest_paths = sorted(package_directory.glob("*/package.json"))
    if not manifest_paths:
        raise RuntimeError(f"Developer environment has no package manifests under {package_directory}")

    components_by_surface: dict[str, list[str]] = {surface: [] for surface in DEVELOPER_ENVIRONMENT_SURFACES}
    for manifest_path in manifest_paths:
        try:
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as error:
            raise RuntimeError(f"Cannot read developer package manifest {manifest_path}: {error}") from error
        if not isinstance(manifest, dict) or manifest.get("complete") is not True:
            raise RuntimeError(f"Developer package manifest is incomplete: {manifest_path}")
        components = manifest.get("components")
        if not isinstance(components, dict):
            raise RuntimeError(f"Developer package manifest has invalid components: {manifest_path}")
        for surface in DEVELOPER_ENVIRONMENT_SURFACES:
            component = components.get(surface)
            if not isinstance(component, str) or not component:
                raise RuntimeError(f"Developer package manifest has no {surface} component: {manifest_path}")
            components_by_surface[surface].append(component)

    ordered_components = [
        component for surface in DEVELOPER_ENVIRONMENT_SURFACES for component in components_by_surface[surface]
    ]
    return tuple(dict.fromkeys(ordered_components))


def _remove_owned_directory(path: Path) -> None:
    """Remove one generated directory without following a redirected root.

    Args:
        path: Filesystem path to process.

    Raises:
        RuntimeError: The path is a symlink or junction, or is not a directory.
    """
    if not path.exists() and not path.is_symlink():
        return
    is_junction = getattr(path, "is_junction", None)
    if path.is_symlink() or (is_junction is not None and is_junction()) or not path.is_dir():
        raise RuntimeError(f"Refusing to remove redirected developer environment path: {path}")
    shutil.rmtree(path)


@contextmanager
def _developer_environment_lock(build_directory: Path, *, exclusive: bool) -> Iterator[None]:
    """Coordinate environment readers with replacement and cleanup.

    Args:
        build_directory: Directory containing the CMake build.
        exclusive: Whether to acquire an exclusive lock.

    Yields:
        Control while the developer-environment lock is held.

    Raises:
        OSError: Locking or unlocking the file fails on Windows.
    """  # noqa: DOC501
    lock_path = build_directory.parent / f".{build_directory.name}-{DEVELOPER_ENVIRONMENT_LOCK_SUFFIX}"
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    with lock_path.open("a+b") as lock_file:
        if os.name == "nt":
            import ctypes
            import msvcrt
            from ctypes import wintypes

            class Overlapped(ctypes.Structure):
                _fields_ = (
                    ("internal", ctypes.c_size_t),
                    ("internal_high", ctypes.c_size_t),
                    ("offset", wintypes.DWORD),
                    ("offset_high", wintypes.DWORD),
                    ("event", wintypes.HANDLE),
                )

            lock_file.seek(0, os.SEEK_END)
            if lock_file.tell() == 0:
                lock_file.write(b"\0")
                lock_file.flush()

            kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
            lock_file_ex = kernel32.LockFileEx
            lock_file_ex.argtypes = (
                wintypes.HANDLE,
                wintypes.DWORD,
                wintypes.DWORD,
                wintypes.DWORD,
                wintypes.DWORD,
                ctypes.POINTER(Overlapped),
            )
            lock_file_ex.restype = wintypes.BOOL
            unlock_file_ex = kernel32.UnlockFileEx
            unlock_file_ex.argtypes = (
                wintypes.HANDLE,
                wintypes.DWORD,
                wintypes.DWORD,
                wintypes.DWORD,
                ctypes.POINTER(Overlapped),
            )
            unlock_file_ex.restype = wintypes.BOOL

            overlapped = Overlapped()
            flags = 0x2 if exclusive else 0  # ``LOCKFILE_EXCLUSIVE_LOCK``.
            handle = msvcrt.get_osfhandle(lock_file.fileno())
            if not lock_file_ex(handle, flags, 0, 1, 0, ctypes.byref(overlapped)):
                raise ctypes.WinError(ctypes.get_last_error())
            try:
                yield
            finally:
                if not unlock_file_ex(handle, 0, 1, 0, ctypes.byref(overlapped)):
                    raise ctypes.WinError(ctypes.get_last_error())
        else:
            import fcntl

            mode = fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH
            fcntl.flock(lock_file.fileno(), mode)
            try:
                yield
            finally:
                fcntl.flock(lock_file.fileno(), fcntl.LOCK_UN)


def _installation_tree_digest(root: Path, *, build_tree: bool = False) -> str:
    """Fingerprint installation files without rereading large binaries.

    Args:
        root: Source, dependency, build, or installed tree to inspect.
        build_tree: Exclude build bookkeeping and previous installation outputs.

    Returns:
        Digest of paths, file identities, modification metadata, and symlink targets.
    """
    ignored = {"__pycache__", ".pytest_cache", ".mypy_cache", ".ruff_cache"}
    build_outputs = {
        DEVELOPER_ENVIRONMENT_DIRECTORY,
        DEVELOPER_ENVIRONMENT_STATE_FILE,
        ARTIFACT_STATE_FILE,
        CONFIGURE_CONTEXT_FILE,
        SOURCE_BUILD_METRICS_FILE,
        "CMakeFiles",
        "CMakeCache.txt",
        "build.ninja",
        "Testing",
        "_build",  # Native test reporters use a relative _build/test-reports directory.
        "install-test",
        "install-contract-consumer",
        "python-tests",
        "examples-dev",
        "examples-rtx-cache",
        "wheels",
    }
    digest = hashlib.sha256()
    visited: set[tuple[int, int]] = set()

    def visit(path: Path, relative: Path) -> None:
        """Include one path and traverse directory links without following cycles.

        Args:
            path: Entry to fingerprint.
            relative: Entry path relative to the tree root.
        """
        if path.name in ignored or path.suffix in (".pyc", ".pyo"):
            return
        if path.parent.name == "conda-meta" and path.name in ("history", "pixi"):
            return
        if (
            build_tree
            and len(relative.parts) == 1
            and (
                path.name in build_outputs
                or path.name.startswith((".", "install_manifest"))
                or (path.name.startswith("source-libraries-") and path.suffix == ".xml")
            )
        ):
            return
        digest.update(relative.as_posix().encode())
        info = path.lstat()
        if path.is_symlink():
            digest.update(os.readlink(path).encode())
            try:
                info = path.stat()
            except FileNotFoundError:
                digest.update(b"missing-target")
                return
        if stat.S_ISDIR(info.st_mode):
            identity = (info.st_dev, info.st_ino)
            if identity in visited:
                return
            visited.add(identity)
            for child in sorted(path.iterdir()):
                visit(child, relative / child.name)
        elif stat.S_ISREG(info.st_mode) and (
            info.st_size <= 65536 or path.suffix in (".cmake", ".json", ".txt", ".tcl", ".ninja")
        ):
            # CMake can rewrite equivalent configuration files during a no-op build.
            digest.update(str(info.st_mode).encode())
            digest.update(path.read_bytes())
        else:
            digest.update(
                repr(
                    (info.st_mode, info.st_size, info.st_mtime_ns, info.st_ctime_ns, info.st_dev, info.st_ino)
                ).encode()
            )
        digest.update(b"\0")

    if root.exists():
        visit(root, Path())
    else:
        digest.update(b"missing")
    return digest.hexdigest()


def _developer_environment_inputs(build_directory: Path) -> dict[str, str] | None:
    """Fingerprint configured sources, generated files, and dependency prefixes.

    Args:
        build_directory: Configured library build directory.

    Returns:
        Installation input digests, or None for an unconfigured tree.
    """
    cache = build_directory / "CMakeCache.txt"
    if not cache.is_file():
        return None
    roots = {LIBRARIES_DIRECTORY, REPOSITORY_ROOT / "licenses", REPOSITORY_ROOT / "LICENSE"}
    configuration = {}
    for line in cache.read_text(encoding="utf-8").splitlines():
        key, separator, value = line.partition("=")
        if separator and value and not key.startswith(("#", "//")):
            # CMake changes help text and cache entry types on the first reconfigure.
            configuration[key.partition(":")[0]] = value
        if (
            separator
            and not key.startswith("CMAKE_INSTALL_")
            and (key.endswith((":PATH", ":FILEPATH")) or key == "CMAKE_HOME_DIRECTORY:INTERNAL")
        ):
            for entry in value.split(";"):
                path = Path(entry)
                if path.is_absolute() and not path.is_relative_to(build_directory):
                    roots.add(path)
    # Avoid traversing a dependency prefix again for each cached file inside it.
    roots = {path for path in roots if not any(parent in roots for parent in path.parents)}
    return {
        "configuration": hashlib.sha256(json.dumps(configuration, sort_keys=True).encode()).hexdigest(),
        "build": _installation_tree_digest(build_directory, build_tree=True),
        "exports": _installation_tree_digest(build_directory / "CMakeFiles" / "Export"),
        **{str(path): _installation_tree_digest(path) for path in sorted(roots)},
    }


def _extract_sdk_archive(archive_path: Path, prefix: Path) -> None:
    """Extract SDK files with bounded expansion and validated paths and links.

    Args:
        archive_path: Producer SDK archive.
        prefix: Temporary environment receiving the archive contents.

    Raises:
        RuntimeError: The decompressed or extracted SDK exceeds the archive size or member limits.
    """
    # Bound the entire decoded stream, including tar metadata, before parsing it.
    with (
        lzma.open(archive_path, "rb") as compressed,
        tempfile.SpooledTemporaryFile(max_size=8 * 1024**2) as decoded,
    ):
        decoded_bytes = 0
        while chunk := compressed.read(1024 * 1024):
            decoded_bytes += len(chunk)
            if decoded_bytes > SDK_ARCHIVE_MAX_BYTES:
                raise RuntimeError(f"Developer SDK exceeds decompression limit: {archive_path}")
            decoded.write(chunk)
        decoded.seek(0)
        # TarFile reads an already bounded, uncompressed stream; it cannot auto-decompress.
        with tarfile.TarFile(fileobj=decoded, mode="r") as archive:
            expanded_bytes = 0
            for count, member in enumerate(archive, start=1):
                expanded_bytes += member.size
                if count > SDK_ARCHIVE_MAX_MEMBERS or expanded_bytes > SDK_ARCHIVE_MAX_BYTES:
                    raise RuntimeError(f"Developer SDK exceeds extraction limits: {archive_path}")
                archive.extract(member, prefix, filter="data")


def _extract_developer_sdks(build_directory: Path, archives: Path, prefix: Path) -> None:
    """Restore native components from SDKs matching the configured package manifests.

    Args:
        build_directory: Configured library build directory.
        archives: Directory containing the producer's SDK archives.
        prefix: Temporary developer environment receiving the native files.

    Raises:
        RuntimeError: A developer SDK archive or its package manifest is missing, or the manifest differs from the
            configured build.
    """
    started = time.monotonic()
    platform_tag = sysconfig.get_platform().replace("-", "_").replace(".", "_")
    restored = 0
    for manifest_path in sorted((build_directory / "packages").glob("*/package.json")):
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        group = manifest_path.parent.name
        archive_path = archives / f"{group}-{manifest['version']}-{platform_tag}-sdk.tar.xz"
        if not archive_path.is_file():
            raise RuntimeError(f"Missing developer SDK archive: {archive_path}")
        _extract_sdk_archive(archive_path, prefix)
        installed_manifest = prefix / "share" / "isaacsim" / "packages" / group / "package.json"
        if not installed_manifest.is_file():
            raise RuntimeError(f"Missing package manifest in developer SDK: {archive_path}")
        if json.loads(installed_manifest.read_text(encoding="utf-8")) != manifest:
            raise RuntimeError(f"Developer SDK manifest differs from configured build: {archive_path}")
        restored += 1
    print(f"Restored {restored} developer SDK archives in {time.monotonic() - started:.2f}s", flush=True)


def _materialize_developer_environment(
    cmake: Path,
    build_directory: Path,
    configuration: str,
    *,
    sdk_archives: Path | None = None,
) -> tuple[str, ...]:
    """Build one complete, consumer-ready developer environment transactionally.

    Args:
        cmake: Path to the CMake executable.
        build_directory: Directory containing the CMake build.
        configuration: Build configuration name.
        sdk_archives: Optional producer SDK directory for native component restoration.

    Returns:
        The resulting value.

    Raises:
        RuntimeError: The environment path is a symlink, junction, or non-directory, or the environment is incomplete
            after installation.
    """
    components = _read_developer_environment_components(build_directory)
    environment_path = build_directory / DEVELOPER_ENVIRONMENT_DIRECTORY
    is_junction = getattr(environment_path, "is_junction", None)
    if environment_path.is_symlink() or (is_junction is not None and is_junction()):
        raise RuntimeError(f"Refusing to replace redirected developer environment path: {environment_path}")
    if environment_path.exists() and not environment_path.is_dir():
        raise RuntimeError(f"Developer environment path is not a directory: {environment_path}")

    # Restored CI builds have already passed artifact-state validation. Their exact SDK
    # manifests are checked below; scanning the entire relocated dependency tree is unnecessary.
    inputs = _developer_environment_inputs(build_directory) if sdk_archives is None else None
    expected = {"schema_version": 1, "configuration": configuration, "components": list(components), "inputs": inputs}
    state_path = build_directory / DEVELOPER_ENVIRONMENT_STATE_FILE
    if inputs is not None:
        with _developer_environment_lock(build_directory, exclusive=False):
            try:
                previous = json.loads(state_path.read_text(encoding="utf-8"))
                if previous == {**expected, "installed": _installation_tree_digest(environment_path)}:
                    print("Reusing unchanged developer environment.")
                    return components
            except (OSError, ValueError):
                pass

    staging_path = Path(tempfile.mkdtemp(prefix=".developer-environment-", dir=build_directory))
    previous_path = staging_path.with_name(f"{staging_path.name}-previous")
    try:
        if sdk_archives is not None:
            _extract_developer_sdks(build_directory, sdk_archives, staging_path)
        install_components = (
            components
            if sdk_archives is None
            else tuple(component for component in components if component.endswith("-python"))
        )
        started = time.monotonic()
        for component in install_components:
            _run(
                [
                    cmake,
                    "--install",
                    build_directory,
                    "--prefix",
                    staging_path,
                    "--component",
                    component,
                    "--config",
                    configuration,
                ],
                environment={"CMAKE_INSTALL_MODE": None, "DESTDIR": None},
                quiet=True,
            )
        print(
            f"Staged {len(install_components)} developer components in {time.monotonic() - started:.2f}s",
            flush=True,
        )
        if not (staging_path / "lib" / "cmake").is_dir() or not (staging_path / "python").is_dir():
            raise RuntimeError(f"Developer environment is incomplete after installation: {staging_path}")

        with _developer_environment_lock(build_directory, exclusive=True):
            if environment_path.exists():
                environment_path.rename(previous_path)
            try:
                staging_path.rename(environment_path)
            except Exception:
                if previous_path.exists() and not environment_path.exists():
                    previous_path.rename(environment_path)
                raise
            _remove_owned_directory(previous_path)
            _remove_owned_directory(build_directory / "examples-dev")
            if inputs is not None:
                _write_json_atomically(
                    state_path, {**expected, "installed": _installation_tree_digest(environment_path)}
                )
    finally:
        _remove_owned_directory(staging_path)
        if environment_path.exists():
            _remove_owned_directory(previous_path)
    return components


def _stages_developer_environment(profile: str, dependency_profile: str, target: str | None) -> bool:
    """Report whether a build selection stages the developer environment.

    Args:
        profile: Build profile name.
        dependency_profile: Dependency profile name.
        target: The one CMake target a build is limited to, if any; such a build stages nothing.

    Returns:
        True for the selection whose builds and test runs materialize the developer environment.
    """
    return profile == "standard" and dependency_profile == "locked" and target is None


def _ensure_developer_environment(cmake: Path, build_directory: Path, configuration: str) -> None:
    """Recreate an omitted developer environment from retained install rules.

    Args:
        cmake: Path to the CMake executable.
        build_directory: Directory containing the CMake build.
        configuration: CMake build type.
    """
    environment_path = build_directory / DEVELOPER_ENVIRONMENT_DIRECTORY
    is_junction = getattr(environment_path, "is_junction", None)
    # Old family shards installed partial environments; rebuild those with all packages.
    if (
        environment_path.is_dir()
        and not (environment_path / ".test-package-groups.json").exists()
        and not environment_path.is_symlink()
        and not (is_junction is not None and is_junction())
        and (environment_path / "lib" / "cmake").is_dir()
        and (environment_path / "python").is_dir()
    ):
        return
    print(f"Rematerializing developer environment from restored build artifact: {environment_path}")
    sdk_archives = os.environ.get("ISAACSIM_TEST_SDK_ARCHIVES")
    options = {}
    if sdk_archives:
        options["sdk_archives"] = Path(sdk_archives)
    _materialize_developer_environment(cmake, build_directory, configuration, **options)


def _validate_artifact_state(
    build_directory: Path,
    *,
    configuration: str,
    profile: str,
    dependency_profile: str,
    repository_root: Path = REPOSITORY_ROOT,
    libraries_directory: Path = LIBRARIES_DIRECTORY,
) -> str:
    """Reject a missing, stale, malformed, or partial completed build.

    Args:
        build_directory: Directory containing the CMake build.
        configuration: Build configuration name.
        profile: Build feature profile.
        dependency_profile: Dependency version profile.
        repository_root: Repository root directory.
        libraries_directory: Directory containing the libraries.

    Returns:
        Repository root recorded by the build-producing checkout.

    Raises:
        RuntimeError: The completed build state is missing, invalid, stale, partial, or has no producer repository
            root.
    """
    path = build_directory / ARTIFACT_STATE_FILE
    try:
        state = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise RuntimeError(f"Completed build state is missing or invalid at {path}: {error}") from error
    expected = _artifact_state_inputs(
        configuration=configuration,
        profile=profile,
        dependency_profile=dependency_profile,
        repository_root=repository_root,
        libraries_directory=libraries_directory,
    )
    if not isinstance(state, dict) or any(state.get(key) != value for key, value in expected.items()):
        raise RuntimeError(f"Completed build state is stale at {path}; rebuild the selected libraries")
    if state.get("targets") != ["all"]:
        raise RuntimeError(f"Completed build state is partial at {path}; rebuild without --target")
    repository_root = state.get("repository_root")
    if not isinstance(repository_root, str) or not repository_root:
        raise RuntimeError(f"Completed build state has no producer repository root at {path}; rebuild the libraries")
    return repository_root


def _relocate_cmake_metadata(
    build_directory: Path,
    producer_root: str,
    consumer_root: Path,
) -> None:
    """Retarget generated CMake metadata after a CI artifact changes checkout roots.

    CTest, install, and compilation-database metadata embed absolute paths to executables,
    sources, dependency environments, build outputs, and child install scripts. GitLab
    executors use a job-specific checkout directory, so a restored build artifact
    must reference the consuming checkout before tests can run it.

    Args:
        build_directory: Directory containing the CMake build.
        producer_root: Producer installation root.
        consumer_root: Consumer build root.

    Raises:
        RuntimeError: The configured CMake metadata is missing or does not reference its recorded producer root.
    """
    source = producer_root.replace("\\", "/").rstrip("/")
    destination = consumer_root.as_posix().rstrip("/")
    if not source or source == destination:
        return

    source_prefix = f"{source}/"
    destination_prefix = f"{destination}/"
    native_source_prefix = source_prefix.replace("/", "\\")
    native_destination_prefix = destination_prefix.replace("/", "\\")
    escaped_source_prefix = source_prefix.replace("/", "\\\\")
    escaped_destination_prefix = destination_prefix.replace("/", "\\\\")

    cache = build_directory / "CMakeCache.txt"
    metadata_files = ((cache,) if cache.is_file() else ()) + tuple(
        path
        for filename in (
            "CTestTestfile.cmake",
            "DartConfiguration.tcl",
            "cmake_install.cmake",
            "InstallScripts.json",
            "compile_commands.json",
        )
        for path in build_directory.rglob(filename)
    )
    if not metadata_files:
        raise RuntimeError(f"Configured module CMake metadata is missing below: {build_directory}")

    relocated = 0
    already_relocated = False
    for path in metadata_files:
        content = path.read_text(encoding="utf-8")
        already_relocated = already_relocated or any(
            prefix in content
            for prefix in (
                destination_prefix,
                native_destination_prefix,
                escaped_destination_prefix,
            )
        )
        # OLD_RPATH describes bytes in the transferred binary, which have not moved.
        # CMake needs the producer value to replace that RPATH during installation.
        parts = re.split(r'(\bOLD_RPATH\s+"(?:[^"\\]|\\.)*")', content)
        for index in range(0, len(parts), 2):
            parts[index] = parts[index].replace(source_prefix, destination_prefix)
            parts[index] = parts[index].replace(native_source_prefix, native_destination_prefix)
            parts[index] = parts[index].replace(escaped_source_prefix, escaped_destination_prefix)
        updated = "".join(parts)
        if updated == content:
            continue
        path.write_text(updated, encoding="utf-8", newline="")
        relocated += 1
    if not relocated and not already_relocated:
        raise RuntimeError(
            f"CMake metadata below {build_directory} does not reference its recorded producer root: {source}"
        )
    if relocated:
        print(f"Relocated {relocated} CMake metadata files from {source} to {destination}")


def _configure(
    cmake: Path,
    ninja: Path,
    python: Path | None,
    build_directory: Path,
    configuration: str,
    profile: _BuildProfile,
    native_runtime_dependencies: Path,
    python_test_dependencies: Path | None,
    python_runtime_dependencies: Path | None,
    python_schema_build_dependencies: Path | None,
    pixi_build_prefix: Path,
    python_license_file: Path,
    coverage_enabled: bool = False,
    msvc_compiler: Path | None = None,
    fresh: bool = False,
    developer_environment: bool = False,
) -> None:
    """Configure one complete library build.

    Args:
        cmake: Pinned CMake executable.
        ninja: Ninja executable.
        python: Module Python executable for a Python-enabled profile.
        build_directory: CMake binary directory.
        configuration: CMake build type.
        profile: CMake feature selection.
        native_runtime_dependencies: Selected native-support Python environment.
        python_test_dependencies: Selected Python test dependency environment.
        python_runtime_dependencies: Selected Python runtime dependency environment.
        python_schema_build_dependencies: Selected USD schema generator dependency environment.
        pixi_build_prefix: Pixi prefix containing native build tools and public headers.
        python_license_file: Selected locked dependency license aggregate.
        coverage_enabled: Whether to instrument supported native targets for coverage.
        msvc_compiler: Explicit MSVC compiler path on Windows.
        fresh: Whether to discard an existing CMake cache before configuring.
        developer_environment: Whether the build stages the developer environment its consumer tests use.

    Raises:
        RuntimeError: A Python-enabled profile is configured without a Python executable.
    """
    command: list[object] = [cmake]
    if fresh:
        command.append("--fresh")
    command.extend(
        [
            "-S",
            LIBRARIES_DIRECTORY,
            "-B",
            build_directory,
            "-G",
            "Ninja",
            f"-DCMAKE_MAKE_PROGRAM={ninja}",
            f"-DCMAKE_BUILD_TYPE={configuration}",
            "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON",
            f"-DBUILD_TESTING={'ON' if profile.testing_enabled else 'OFF'}",
            f"-DISAACSIM_ENABLE_PYTHON={'ON' if profile.python_enabled else 'OFF'}",
            f"-DISAACSIM_ENABLE_PYTHON_BINDINGS={'ON' if profile.bindings_enabled else 'OFF'}",
            f"-DISAACSIM_WARNINGS_AS_ERRORS={'ON' if profile.warnings_as_errors else 'OFF'}",
            "-DISAACSIM_ENFORCE_COMPLETE_PACKAGES=ON",
            f"-DISAACSIM_ENABLE_COVERAGE={'ON' if coverage_enabled else 'OFF'}",
            f"-DISAACSIM_PYTHON_COVERAGE_DIR={os.environ.get('ISAACSIM_PYTHON_COVERAGE_DIR', '')}",
            f"-DISAACSIM_PUBLIC_DEPS_ROOT={pixi_build_prefix}",
            f"-DISAACSIM_NATIVE_RUNTIME_DEPS_DIR={native_runtime_dependencies}",
            f"-DISAACSIM_COLLECTED_PYTHON_LICENSE_FILE={python_license_file}",
            f"-DISAACSIM_DEVELOPER_ENVIRONMENT={'ON' if developer_environment else 'OFF'}",
        ]
    )
    if msvc_compiler is not None:
        command.extend(
            (
                f"-DCMAKE_C_COMPILER={msvc_compiler}",
                f"-DCMAKE_CXX_COMPILER={msvc_compiler}",
            )
        )
    elif sys.platform == "linux":
        compiler = pixi_build_prefix / "bin" / f"{platform.machine().lower()}-conda-linux-gnu"
        command.extend(
            (
                f"-DCMAKE_C_COMPILER={compiler}-gcc",
                f"-DCMAKE_CXX_COMPILER={compiler}-g++",
                f"-DCMAKE_CUDA_HOST_COMPILER={compiler}-g++",
            )
        )
    if profile.python_enabled:
        if python is None:
            raise RuntimeError("A Python-enabled profile requires the module Python executable")
        command.append(f"-DPython_EXECUTABLE={python}")
        if python_test_dependencies is not None:
            command.append(f"-DISAACSIM_PYTHON_TEST_DEPS_DIR={python_test_dependencies}")
        if python_runtime_dependencies is not None:
            command.append(f"-DISAACSIM_PYTHON_RUNTIME_DEPS_DIR={python_runtime_dependencies}")
        if python_schema_build_dependencies is not None:
            command.append(f"-DISAACSIM_PYTHON_SCHEMA_BUILD_DEPS_DIR={python_schema_build_dependencies}")
    _run(command)


def _worker_jobs(requested: int | None, environment_variable: str) -> int:
    """Resolve a CLI or CMake/CTest environment limit within the available CPUs.

    Args:
        requested: Explicit CLI worker limit, or None for the environment/default.
        environment_variable: CMake or CTest worker-count variable.

    Returns:
        Positive worker count bounded by the CPU allocation.

    Raises:
        RuntimeError: The environment variable is not a positive integer.
    """
    if requested is None and (value := os.environ.get(environment_variable)):
        try:
            requested = int(value)
        except ValueError as error:
            raise RuntimeError(f"{environment_variable} must be a positive integer") from error
        # CTest uses zero to request automatic parallelism; still honor our CPU budget.
        if environment_variable == "CTEST_PARALLEL_LEVEL" and requested == 0:
            requested = None
        elif requested < 1:
            raise RuntimeError(f"{environment_variable} must be a positive integer")
    return _BUILD_RESOURCES.resolve_jobs(requested)


def _build(
    cmake: Path,
    build_directory: Path,
    configuration: str,
    target: str | None,
    jobs: int | None,
) -> None:
    """Build one configured library tree.

    Args:
        cmake: Pinned CMake executable.
        build_directory: CMake binary directory.
        configuration: CMake build type.
        target: Optional CMake target.
        jobs: Optional parallel job count.
    """
    command: list[object] = [
        cmake,
        "--build",
        build_directory,
        "--config",
        configuration,
    ]
    if target:
        command.extend(("--target", target))
    command.extend(("--parallel", _worker_jobs(jobs, "CMAKE_BUILD_PARALLEL_LEVEL")))
    _run(command)


def _read_junit_cases(report: Path) -> list[element_tree.Element]:
    """Read detailed cases, leaving missing or incomplete reports to their wrapper.

    Args:
        report: Detailed JUnit report path.

    Returns:
        Test cases available in a well-formed report.
    """
    try:
        return list(element_tree.parse(report).getroot().iter("testcase"))
    except FileNotFoundError:
        return []
    except element_tree.ParseError as error:
        print(f"Ignoring incomplete JUnit report {report}: {error}", file=sys.stderr)
        return []


def _expand_junit_case(
    wrapper: element_tree.Element, details: list[element_tree.Element]
) -> list[element_tree.Element]:
    """Replace an enclosing result with its details without hiding process failures.

    Args:
        wrapper: CTest or example-phase result enclosing the detailed cases.
        details: Cases reported by the enclosed test runner.

    Returns:
        Detailed cases, plus any otherwise unreported wrapper failure.
    """
    if not details or wrapper.find("skipped") is not None:
        return [wrapper]
    wrapper_failed = wrapper.find("failure") is not None or wrapper.find("error") is not None
    details_failed = any(case.find("failure") is not None or case.find("error") is not None for case in details)
    # A timeout or crash can occur after the inner runner writes passing results.
    # Keep that failure, charging only time not already represented by its children.
    abnormal_exit = wrapper.get("process_exit_code") not in (None, "0", "1") or (
        wrapper.get("status") == "fail"
        and any(failure.get("message") != "Failed" for failure in wrapper.findall("failure"))
    )
    if wrapper_failed and (not details_failed or abnormal_exit):
        detail_time = sum(float(case.get("time", "0")) for case in details)
        wrapper.set("time", str(max(0.0, float(wrapper.get("time", "0")) - detail_time)))
        return [*details, wrapper]
    return details


def _write_combined_junit(build_directory: Path, ctest_report: Path) -> None:
    """Publish one report with each test and its duration counted once.

    Keep the original CTest, pytest, and example reports as diagnostic artifacts.
    The combined report replaces enclosing CTest and example-phase cases with
    detailed results when available, and retains native and infrastructure tests.

    Args:
        build_directory: Directory containing the detailed test reports.
        ctest_report: Original CTest JUnit output for this invocation.
    """
    if not ctest_report.is_file():
        return
    suite = element_tree.Element("testsuite", name="libraries")
    for case in _read_junit_cases(ctest_report):
        name = case.get("name", "")
        details: list[element_tree.Element] = []
        report = _TEST_GROUPS.case_report_name(name)
        if report:
            details = _read_junit_cases(build_directory / report)
        elif name == "tests-examples":
            phases = _read_junit_cases(build_directory / "source-libraries-examples-phases.xml")
            # Preparation persists independently so a timeout cannot erase completed
            # builds. Execution wins duplicate keys after a successful final merge.
            examples_by_name = {}
            for filename in ("source-libraries-examples-cases-preparation.xml", "source-libraries-examples-cases.xml"):
                for example in _read_junit_cases(build_directory / filename):
                    examples_by_name[(example.get("classname"), example.get("name"))] = example
            examples = list(examples_by_name.values())
            expanded_examples = False
            for phase in phases:
                if phase.get("name") == "Validate the untouched examples collection and test its examples":
                    details.extend(_expand_junit_case(phase, examples))
                    expanded_examples = True
                else:
                    details.append(phase)
            if not expanded_examples:
                details.extend(examples)
        suite.extend(_expand_junit_case(case, details))
    cases = list(suite)
    suite.set("tests", str(len(cases)))
    suite.set("time", str(sum(float(case.get("time", "0")) for case in cases)))
    for tag, attribute in (("failure", "failures"), ("error", "errors"), ("skipped", "skipped")):
        suite.set(attribute, str(sum(case.find(tag) is not None for case in cases)))
    element_tree.ElementTree(suite).write(
        build_directory / "source-libraries-junit.xml", encoding="utf-8", xml_declaration=True
    )


def _write_test_group_selection(
    ctest: Path,
    build_directory: Path,
    configuration: str,
    group: str,
    junit_output: Path | None = None,
    timeout: int | None = None,
) -> Path:
    """Write one exhaustive, disjoint partition of the configured CTest inventory.

    Args:
        ctest: Pinned CTest executable.
        build_directory: CMake binary directory.
        configuration: CMake build type.
        group: The native/infrastructure shard, the Python shard, or the documentation snippets shard.
        junit_output: Optional path of the CTest JUnit report.
        timeout: Default per-test timeout passed to CTest, if any.

    Returns:
        File containing the exact CTest names assigned to the requested shard.

    Raises:
        RuntimeError: The group is unknown, enumeration fails, the CTest inventory is malformed (not a list, a test name
            is empty or spans several lines, or test names are duplicated), or the shard is empty.
    """  # noqa: DOC501
    if group not in _TEST_GROUPS.LIBRARY_TEST_GROUPS:
        raise RuntimeError(f"Unknown CTest partition: {group}")
    enumeration = subprocess.run(
        [str(ctest), "--test-dir", str(build_directory), "-C", configuration, "--show-only=json-v1"],
        cwd=REPOSITORY_ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    if enumeration.returncode:
        raise RuntimeError(f"Cannot enumerate CTest tests for {group}: {enumeration.stdout}{enumeration.stderr}")
    try:
        inventory = json.loads(enumeration.stdout)
        tests = inventory["tests"]
        if not isinstance(tests, list):
            raise ValueError("Tests must be a list")
        names = [test["name"] for test in tests]
        if any(not isinstance(name, str) or not name or "\n" in name or "\r" in name for name in names):
            raise ValueError("Test names must be nonempty single-line strings")
        if len(set(names)) != len(names):
            raise ValueError("Duplicate CTest names")
    except (KeyError, TypeError, ValueError) as error:
        raise RuntimeError(f"Invalid CTest inventory for {group}: {error}") from error

    selected = [name for name in names if _TEST_GROUPS.partition_for_test(name) == group]
    if not selected:
        raise RuntimeError(f"CTest partition {group} contains no tests")
    selection = build_directory / f"ctest-selection-{group}.txt"
    selection.write_text("\n".join(selected) + "\n", encoding="utf-8")
    print(f"CTest partition {group}: {len(selected)} of {len(names)} configured tests", flush=True)
    return selection


def _run_tests(
    cmake: Path,
    build_directory: Path,
    configuration: str,
    junit_output: Path | None,
    timeout: int | None,
    test_jobs: int | None,
    test_regex: str | None,
    exclude_test_regex: str | None,
    test_verbose: bool = False,
) -> None:
    """Run CTest with the executable paired with the pinned CMake.

    Args:
        cmake: Pinned CMake executable.
        build_directory: CMake binary directory.
        configuration: CMake build type.
        junit_output: Optional raw CTest report path; also writes source-libraries-junit.xml in the build directory.
        timeout: Optional per-test timeout in seconds.
        test_jobs: Optional parallel test job count.
        test_regex: Optional regular expression selecting CTest tests by name.
        exclude_test_regex: Optional regular expression excluding CTest tests by name.
        test_verbose: Stream test output as it is produced.

    Raises:
        RuntimeError: If the build tree or pinned CTest executable is missing.
    """
    group = _TEST_GROUPS.read_library_test_group()
    if not (build_directory / "CTestTestfile.cmake").is_file():
        raise RuntimeError(
            f"Configured module test build is missing: {build_directory}. "
            "Run the matching profile build before --test-only."
        )
    ctest = cmake.with_name(f"ctest{cmake.suffix}")
    if not ctest.is_file():
        raise RuntimeError(f"Pinned CTest is missing: {ctest}")
    ctest = _require_executable(ctest, "Pinned CTest")
    command: list[object] = [
        ctest,
        "--test-dir",
        build_directory,
        "--output-on-failure",
        "--no-tests=error",
        "-C",
        configuration,
    ]
    if test_verbose:
        command.append("--verbose")
    if junit_output is not None:
        junit_output = junit_output.resolve()
        junit_output.parent.mkdir(parents=True, exist_ok=True)
        # Remove earlier reports before CTest: a timeout or a narrower selection
        # must not publish cases left by an earlier invocation or build artifact.
        for pattern in (
            "source-libraries-python-*.xml",
            "source-libraries-snippets-*.xml",
            "source-libraries-context-contracts.xml",
            "source-libraries-examples-phases.xml",
            "source-libraries-examples-cases.xml",
            "source-libraries-examples-cases-preparation.xml",
            "source-libraries-junit.xml",
        ):
            for report in build_directory.glob(pattern):
                report.unlink()
        junit_output.unlink(missing_ok=True)
        command.extend(("--output-junit", junit_output))
    if timeout is not None:
        command.extend(("--timeout", timeout))
    workers = _worker_jobs(test_jobs, "CTEST_PARALLEL_LEVEL")
    command.extend(("--parallel", workers))
    child_jobs = min(
        max(1, _BUILD_RESOURCES.available_cpu_count() // workers),
        _worker_jobs(None, "CMAKE_BUILD_PARALLEL_LEVEL"),
    )
    if test_regex is not None:
        command.extend(("-R", test_regex))
    if exclude_test_regex is not None:
        command.extend(("-E", exclude_test_regex))
    if group:
        selection = _write_test_group_selection(ctest, build_directory, configuration, group, junit_output, timeout)
        command.extend(("--tests-from-file", selection))
    try:
        environment = {"CMAKE_BUILD_PARALLEL_LEVEL": str(child_jobs)}
        if group:
            # This selection belongs to the outer CTest invocation. Nested build-tool
            # tests and example launchers must not inherit the CI job's partition.
            environment["ISAACSIM_LIBRARY_TEST_GROUP"] = None
        _run(command, environment=environment)
    finally:
        # CTest exits nonzero on failures, which still need a usable CI report.
        if junit_output is not None:
            _write_combined_junit(build_directory, junit_output)


def _build_wheels(
    cmake: Path,
    python: Path,
    build_directory: Path,
    configuration: str,
    groups: Sequence[str],
    output_directory: Path | None,
    python_build_dependencies: Path,
    variants: dict[str, str] | None = None,
    jobs: int | None = None,
) -> None:
    """Assemble wheels from one completed library build.

    Args:
        cmake: Pinned CMake executable.
        python: Module Python executable.
        build_directory: CMake binary directory.
        configuration: CMake build type.
        groups: Optional distribution names to assemble.
        output_directory: Optional wheel output directory.
        python_build_dependencies: Selected wheel frontend/backend environment.
        variants: Optional wheel payload variant selected for each distribution.
        jobs: Optional maximum number of concurrent wheel assembly jobs.
    """
    command: list[object] = [
        python,
        "-s",
        LIBRARIES_DIRECTORY / "packaging" / "wheel.py",
        "--repo-root",
        REPOSITORY_ROOT,
        "--build-dir",
        build_directory,
        "--config",
        configuration.lower(),
        "--cmake",
        cmake,
        "--output-dir",
        (output_directory.resolve() if output_directory else LIBRARY_ARTIFACT_ROOT / configuration.lower()),
        "--build-deps-dir",
        python_build_dependencies,
    ]
    if jobs is not None:
        command.extend(("--jobs", jobs))
    for group in groups:
        command.extend(("--group", group))
    for group, variant in sorted((variants or {}).items()):
        command.extend(("--variant", f"{group}={variant}"))
    _run(command, environment={"PYTHONPATH": str(python_build_dependencies)})


def _validate_wheelhouse(
    python: Path,
    wheel_directory: Path,
    metrics_output: Path,
    runtime_dependencies: Path,
    schema_dependencies: Path,
    requirements: list[str],
    forbidden_distributions: list[str],
) -> None:
    """Install and validate a wheelhouse with the pinned module interpreter.

    Args:
        python: Module Python executable.
        wheel_directory: Directory containing wheel artifacts.
        metrics_output: Install metrics output path.
        runtime_dependencies: Locked runtime dependency site-packages.
        schema_dependencies: Locked schema dependency site-packages.
        requirements: Local wheel names and extras to install instead of the whole wheelhouse.
        forbidden_distributions: Distribution names that must not be installed.
    """
    python_path = os.pathsep.join((str(runtime_dependencies), str(schema_dependencies)))
    _run(
        [
            python,
            "-s",
            LIBRARIES_DIRECTORY / "packaging" / "validate_wheelhouse.py",
            wheel_directory.resolve(),
            "--metrics-output",
            metrics_output.resolve(),
            *(argument for requirement in requirements for argument in ("--requirement", requirement)),
            *(argument for name in forbidden_distributions for argument in ("--forbid-distribution", name)),
        ],
        environment={"PYTHONPATH": python_path},
    )


def _parse_arguments() -> argparse.Namespace:
    """Parse command-line arguments.

    Returns:
        The resulting value.
    """
    parser = argparse.ArgumentParser(
        prog="build.bat" if os.name == "nt" else "build.sh",
        description=__doc__,
    )
    configurations = parser.add_argument_group("configurations")
    configurations.add_argument("-r", "--release", action="store_true", help="Build Release.")
    configurations.add_argument("-d", "--debug", action="store_true", help="Build Debug.")
    clean_group = parser.add_mutually_exclusive_group()
    clean_group.add_argument(
        "-c",
        "--clean",
        action="store_true",
        help="Remove selected build trees and exit.",
    )
    clean_group.add_argument(
        "-x",
        "--rebuild",
        action="store_true",
        help="Remove selected build trees before building.",
    )
    parser.add_argument("-g", "--generate", action="store_true", help="Configure without building.")
    parser.add_argument("-t", "--target", help="Build one CMake target.")
    parser.add_argument("-j", "--jobs", type=int, help="Maximum parallel build jobs.")
    parser.add_argument(
        "--profile",
        choices=tuple(_BUILD_PROFILES),
        default="standard",
        help="Feature profile to configure.",
    )
    parser.add_argument("--test", action="store_true", help="Run CTest after building.")
    parser.add_argument(
        "--skip-developer-environment",
        action="store_true",
        help="Skip the local developer installation when producing clean CI artifacts; requires --rebuild.",
    )
    parser.add_argument(
        "--coverage",
        action="store_true",
        help="Instrument supported native targets for coverage.",
    )
    parser.add_argument(
        "--test-only",
        action="store_true",
        help="Run CTest from an existing build tree without configuring or building.",
    )
    parser.add_argument(
        "--junit-output",
        type=Path,
        help="Write CTest results as JUnit XML; requires --test or --test-only.",
    )
    parser.add_argument(
        "--test-timeout",
        type=int,
        help="Maximum seconds for each CTest test; requires --test or --test-only.",
    )
    parser.add_argument(
        "--restore-only",
        action="store_true",
        help="Retarget an existing CI build tree to this checkout without configuring, building, or testing.",
    )
    parser.add_argument(
        "--test-verbose", action="store_true", help="Stream CTest output; requires --test or --test-only."
    )
    parser.add_argument(
        "--test-jobs",
        type=int,
        help="Maximum parallel CTest jobs; requires --test or --test-only.",
    )
    parser.add_argument(
        "--test-regex",
        help="Run only CTest tests whose names match this regular expression; requires --test or --test-only.",
    )
    parser.add_argument(
        "--exclude-test-regex",
        action="append",
        help="Exclude CTest tests whose names match this regular expression; requires --test or --test-only.",
    )
    parser.add_argument("--wheel", action="store_true", help="Assemble Python wheels after building.")
    parser.add_argument("--wheel-jobs", type=int, help="Maximum concurrent wheel jobs (default: up to four CPUs).")
    parser.add_argument(
        "--validate-wheelhouse",
        type=Path,
        help="Install and validate an existing wheelhouse without configuring or building libraries.",
    )
    parser.add_argument(
        "--install-metrics-output",
        type=Path,
        help="Write metrics from --validate-wheelhouse to this JSON path.",
    )
    parser.add_argument(
        "--install-requirement",
        action="append",
        default=[],
        help="Select a local wheel name with optional extras for --validate-wheelhouse; repeat to combine roots.",
    )
    parser.add_argument(
        "--forbid-distribution",
        action="append",
        default=[],
        help="Reject an installed distribution during --validate-wheelhouse; repeat as needed.",
    )
    parser.add_argument(
        "--group",
        action="append",
        default=[],
        help="Wheel distribution to assemble; repeat as needed.",
    )
    parser.add_argument("--output-dir", type=Path, help="Wheel output directory.")
    parser.add_argument(
        "--pull-only",
        action="store_true",
        help="Populate Packman dependencies and every supported Pixi environment, then exit.",
    )
    parser.add_argument(
        "--no-pull",
        action="store_true",
        help="Require current local dependency environments without network access.",
    )
    parser.add_argument(
        "--dependency-profile",
        choices=("locked", "minimum"),
        default="locked",
        help="Select locked or minimum Python build/test dependencies.",
    )
    arguments = parser.parse_args()
    if arguments.test or arguments.test_only:
        try:
            _TEST_GROUPS.read_library_test_group()
        except ValueError as error:
            parser.error(str(error))
    packaging_requested = arguments.wheel
    if arguments.skip_developer_environment and (
        not arguments.rebuild
        or arguments.test
        or arguments.test_only
        or arguments.clean
        or arguments.generate
        or arguments.pull_only
        or arguments.validate_wheelhouse is not None
    ):
        parser.error("--skip-developer-environment requires --rebuild without tests")
    if arguments.jobs is not None and arguments.jobs < 1:
        parser.error("--jobs must be greater than zero")
    if arguments.wheel_jobs is not None and (arguments.wheel_jobs < 1 or not arguments.wheel):
        parser.error("--wheel-jobs requires --wheel and a positive worker count")
    if arguments.test_jobs is not None and arguments.test_jobs < 1:
        parser.error("--test-jobs must be greater than zero")
    if arguments.test_timeout is not None and arguments.test_timeout < 1:
        parser.error("--test-timeout must be greater than zero")
    if arguments.test and arguments.test_only:
        parser.error("--test and --test-only are mutually exclusive")
    if arguments.restore_only and (
        arguments.test
        or arguments.test_only
        or arguments.clean
        or arguments.rebuild
        or arguments.generate
        or arguments.pull_only
        or arguments.target
        or arguments.coverage
        or packaging_requested
        or arguments.jobs
        or arguments.skip_developer_environment
        or arguments.validate_wheelhouse is not None
    ):
        parser.error("--restore-only cannot be combined with build, test, clean, packaging, or --pull-only options")
    if arguments.pull_only and (
        arguments.clean
        or arguments.rebuild
        or arguments.generate
        or arguments.target
        or arguments.test
        or arguments.test_only
        or arguments.coverage
        or packaging_requested
        or arguments.group
        or arguments.output_dir
        or arguments.junit_output
        or arguments.test_timeout
        or arguments.test_jobs
        or arguments.test_verbose
        or arguments.test_regex
        or arguments.exclude_test_regex
        or arguments.jobs
        or arguments.no_pull
        or arguments.validate_wheelhouse
        or arguments.install_metrics_output
    ):
        parser.error("--pull-only cannot be combined with build, clean, packaging, or --no-pull options")
    if arguments.generate and (arguments.test or arguments.test_only or packaging_requested):
        parser.error("--generate cannot be combined with --test, --test-only, --wheel,")
    if arguments.clean and (
        arguments.generate
        or arguments.test
        or arguments.test_only
        or arguments.coverage
        or packaging_requested
        or arguments.target
    ):
        parser.error("--clean cannot be combined with build actions")
    if arguments.test_only and (
        arguments.rebuild or arguments.target or arguments.coverage or packaging_requested or arguments.jobs
    ):
        parser.error("--test-only cannot be combined with --rebuild, --target, --coverage, packaging, or --jobs")
    if arguments.group and not arguments.wheel:
        parser.error("--group requires --wheel")
    if arguments.install_metrics_output is not None and arguments.validate_wheelhouse is None:
        parser.error("--install-metrics-output requires --validate-wheelhouse")
    if (arguments.install_requirement or arguments.forbid_distribution) and arguments.validate_wheelhouse is None:
        parser.error("--install-requirement and --forbid-distribution require --validate-wheelhouse")
    if arguments.validate_wheelhouse is not None and (
        arguments.clean
        or arguments.rebuild
        or arguments.generate
        or arguments.target
        or arguments.test
        or arguments.test_only
        or arguments.coverage
        or packaging_requested
        or arguments.group
        or arguments.output_dir
        or arguments.junit_output
        or arguments.test_timeout
        or arguments.test_jobs
        or arguments.test_verbose
        or arguments.test_regex
        or arguments.exclude_test_regex
        or arguments.jobs
    ):
        parser.error("--validate-wheelhouse cannot be combined with build, test, or packaging actions")
    if arguments.output_dir and not packaging_requested:
        parser.error("--output-dir requires --wheel")
    if arguments.release and arguments.debug and packaging_requested:
        parser.error("--wheel accept one configuration at a time")
    if arguments.target and packaging_requested:
        parser.error("--target cannot be combined with --wheel")
    if packaging_requested and arguments.profile != "standard":
        parser.error("--wheel require --profile standard")
    if (arguments.test or arguments.test_only) and not _BUILD_PROFILES[arguments.profile].testing_enabled:
        parser.error(f"--test is unavailable for the {arguments.profile} profile")
    if (
        arguments.junit_output
        or arguments.test_timeout
        or arguments.test_jobs
        or arguments.test_verbose
        or arguments.test_regex
        or arguments.exclude_test_regex
    ) and not (arguments.test or arguments.test_only):
        parser.error(
            "--junit-output, --test-timeout, --test-jobs, --test-verbose, --test-regex, and --exclude-test-regex require "
            "--test or --test-only"
        )
    if arguments.dependency_profile != "locked" and not _BUILD_PROFILES[arguments.profile].python_enabled:
        parser.error("--dependency-profile minimum requires a Python-enabled build profile")
    return arguments


def _get_build_directory(profile_name: str, configuration: str, dependency_profile: str = "locked") -> Path:
    """Return the canonical binary directory for a build selection.

    Args:
        profile_name: Supported build profile name.
        configuration: CMake build type.
        dependency_profile: Python dependency compatibility selection.

    Returns:
        Binary directory below the repository's `_build` root.
    """
    configuration_name = configuration.lower()
    if profile_name == "standard":
        suffix = configuration_name
    elif configuration == "Release":
        suffix = profile_name
    else:
        suffix = f"{profile_name}-{configuration_name}"
    if dependency_profile != "locked":
        suffix = f"{suffix}-{dependency_profile}"
    return BUILD_ROOT / f"isaacsim-libraries-{suffix}"


def _main() -> int:
    """Build all selected configurations.

    Returns:
        The resulting value.

    Raises:
        RuntimeError: Wheelhouse validation or wheel assembly is requested without the required Python executable or
            dependency environments.
    """
    arguments = _parse_arguments()
    packaging_requested = arguments.wheel
    exclude_test_regex = None
    if arguments.exclude_test_regex:
        exclude_test_regex = arguments.exclude_test_regex[0]
        if len(arguments.exclude_test_regex) > 1:
            exclude_test_regex = "|".join(f"({pattern})" for pattern in arguments.exclude_test_regex)
    configurations = []
    if arguments.release or not arguments.debug:
        configurations.append("Release")
    if arguments.debug:
        configurations.append("Debug")

    build_directories = {
        configuration: _get_build_directory(arguments.profile, configuration, arguments.dependency_profile)
        for configuration in configurations
    }
    if arguments.clean:
        for build_directory in build_directories.values():
            with _developer_environment_lock(build_directory, exclusive=True):
                if build_directory.exists():
                    print(f"Removing {build_directory}")
                    shutil.rmtree(build_directory)
        return 0

    profile = _BUILD_PROFILES[arguments.profile]
    host = _detect_host_platform()
    if not arguments.no_pull:
        _pull_dependencies(host)
    if arguments.pull_only:
        return 0

    if arguments.rebuild:
        for build_directory in build_directories.values():
            with _developer_environment_lock(build_directory, exclusive=True):
                if build_directory.exists():
                    print(f"Removing {build_directory}")
                    shutil.rmtree(build_directory)

    wheel_groups = list(dict.fromkeys(arguments.group))
    pixi_build_prefix = _read_pixi_dependency_path(PIXI_BUILD_PREFIX_VARIABLE)
    cmake = _find_build_tool(pixi_build_prefix, host, "cmake")

    msvc_compiler = (
        ensure_windows_msvc_environment(require_debug_runtime="Debug" in configurations)
        if host.name == "windows-x86_64"
        else None
    )

    if arguments.test_only or arguments.restore_only:
        for configuration, build_directory in build_directories.items():
            producer_root = _validate_artifact_state(
                build_directory,
                configuration=configuration,
                profile=arguments.profile,
                dependency_profile=arguments.dependency_profile,
            )
            _relocate_cmake_metadata(build_directory, producer_root, REPOSITORY_ROOT)
            if arguments.restore_only:
                continue
            # Examples install their own SDK/Python prefixes. Only this exact selection can
            # bypass the developer view; broader expressions may include its consumers.
            if (
                _stages_developer_environment(arguments.profile, arguments.dependency_profile, arguments.target)
                and arguments.test_regex != "^tests-examples$"
            ):
                _ensure_developer_environment(cmake, build_directory, configuration)
            junit_output = arguments.junit_output
            if junit_output is not None and len(build_directories) > 1:
                junit_output = junit_output.with_name(
                    f"{junit_output.stem}-{configuration.lower()}{junit_output.suffix}"
                )
            _run_tests(
                cmake,
                build_directory,
                configuration,
                junit_output,
                arguments.test_timeout,
                arguments.test_jobs,
                arguments.test_regex,
                exclude_test_regex,
                test_verbose=arguments.test_verbose,
            )
        return 0

    native_runtime_dependencies = _read_pixi_dependency_path(PIXI_NATIVE_RUNTIME_DEPS_VARIABLE)

    if profile.python_enabled:
        python = Path(sys.executable)
        python_runtime_dependencies = _read_pixi_dependency_path(PIXI_RUNTIME_DEPS_VARIABLE)
        python_schema_build_dependencies = _read_pixi_dependency_path(PIXI_SCHEMA_BUILD_DEPS_VARIABLE)
        python_test_dependencies = _read_pixi_dependency_path(PIXI_TEST_DEPS_VARIABLE)
    else:
        python = None
        python_runtime_dependencies = None
        python_schema_build_dependencies = None
        python_test_dependencies = None

    if arguments.validate_wheelhouse is not None:
        if python is None or python_runtime_dependencies is None or python_schema_build_dependencies is None:
            raise RuntimeError("Wheelhouse validation requires the module Python dependency environments")
        metrics_output = arguments.install_metrics_output or (
            arguments.validate_wheelhouse / "wheel_install_metrics.json"
        )
        _validate_wheelhouse(
            python,
            arguments.validate_wheelhouse,
            metrics_output,
            python_runtime_dependencies,
            python_schema_build_dependencies,
            arguments.install_requirement,
            arguments.forbid_distribution,
        )
        return 0

    python_build_dependencies = None
    if packaging_requested:
        if python is None:
            raise RuntimeError("Wheel assembly requires the module Python executable")
        python_build_dependencies = _read_pixi_dependency_path(PIXI_WHEEL_BUILD_DEPS_VARIABLE)

    ninja = _find_build_tool(pixi_build_prefix, host, "ninja")
    python_license_file = _read_pixi_license_file()

    for configuration, build_directory in build_directories.items():
        if arguments.output_dir:
            artifact_directory = arguments.output_dir.resolve()
        else:
            artifact_directory = LIBRARY_ARTIFACT_ROOT / configuration.lower()
        context = _configure_context()
        if msvc_compiler is not None:
            context["msvc_compiler"] = str(msvc_compiler)
        refresh_reason = _configuration_refresh_reason(build_directory, context)
        if refresh_reason:
            print(f"Refreshing CMake configuration because {refresh_reason}.")
        (build_directory / ARTIFACT_STATE_FILE).unlink(missing_ok=True)
        build_started = time.perf_counter()
        configure_started = build_started
        _configure(
            cmake,
            ninja,
            python,
            build_directory,
            configuration,
            profile,
            native_runtime_dependencies,
            python_test_dependencies,
            python_runtime_dependencies,
            python_schema_build_dependencies,
            pixi_build_prefix,
            python_license_file,
            coverage_enabled=arguments.coverage,
            msvc_compiler=msvc_compiler,
            fresh=refresh_reason is not None,
            developer_environment=_stages_developer_environment(
                arguments.profile, arguments.dependency_profile, arguments.target
            ),
        )
        configure_duration = time.perf_counter() - configure_started
        _write_json_atomically(build_directory / CONFIGURE_CONTEXT_FILE, context)
        if arguments.generate:
            continue
        compile_started = time.perf_counter()
        _build(cmake, build_directory, configuration, arguments.target, arguments.jobs)
        compile_duration = time.perf_counter() - compile_started
        developer_environment_components = None
        materialize_started = time.perf_counter()
        if _stages_developer_environment(arguments.profile, arguments.dependency_profile, arguments.target):
            if arguments.skip_developer_environment:
                # Restored benchmark/example consumers still need the component contract.
                developer_environment_components = _read_developer_environment_components(build_directory)
            else:
                developer_environment_components = _materialize_developer_environment(
                    cmake,
                    build_directory,
                    configuration,
                )
        materialize_duration = time.perf_counter() - materialize_started
        _write_artifact_state(
            build_directory,
            configuration=configuration,
            profile=arguments.profile,
            dependency_profile=arguments.dependency_profile,
            target=arguments.target,
            developer_environment_components=developer_environment_components,
        )
        source_build_metrics = {
            "schema_version": 1,
            "configuration": configuration,
            "profile": arguments.profile,
            "rebuild": arguments.rebuild,
            "configure_duration_seconds": round(configure_duration, 6),
            "compile_duration_seconds": round(compile_duration, 6),
            "materialize_duration_seconds": round(materialize_duration, 6),
            "developer_environment_skipped": arguments.skip_developer_environment,
            "total_duration_seconds": round(time.perf_counter() - build_started, 6),
            **_directory_storage(build_directory),
        }
        _write_json_atomically(build_directory / SOURCE_BUILD_METRICS_FILE, source_build_metrics)
        print(
            f"Source library build: {source_build_metrics['total_duration_seconds']:.2f} seconds, "
            f"{source_build_metrics['disk_size_bytes'] / (1024 * 1024 * 1024):.2f} GiB on disk"
        )
        if arguments.test:
            junit_output = arguments.junit_output
            if junit_output is not None and len(build_directories) > 1:
                junit_output = junit_output.with_name(
                    f"{junit_output.stem}-{configuration.lower()}{junit_output.suffix}"
                )
            _run_tests(
                cmake,
                build_directory,
                configuration,
                junit_output,
                arguments.test_timeout,
                arguments.test_jobs,
                arguments.test_regex,
                exclude_test_regex,
                test_verbose=arguments.test_verbose,
            )
        if packaging_requested:
            if python is None or python_build_dependencies is None:
                raise RuntimeError("Wheel assembly requires the module Python dependency environment")
            _build_wheels(
                cmake,
                python,
                build_directory,
                configuration,
                wheel_groups,
                artifact_directory,
                python_build_dependencies,
                jobs=arguments.wheel_jobs,
            )
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(_main())
    except (RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        print(f"error: {error}", file=sys.stderr)
        raise SystemExit(1) from error
