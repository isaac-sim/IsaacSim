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

"""Read-only diagnostics for example hosts and managed environments."""

from __future__ import annotations

import asyncio
import json
import os
import platform
import shutil
import subprocess
import sys
from pathlib import Path

from isaacsim_cli.core.backend import BackendError, LocalBackend, find_checkout_root
from isaacsim_cli.core.models import DEFAULT_PYTHON
from isaacsim_cli.core.release import decode_release_catalog, load_release
from isaacsim_cli.core.wheels import WheelBackend, host_platform
from packaging.version import Version


class DoctorUsageError(BackendError):
    """Invalid doctor selection or option combination."""


def _probe_python(python: str) -> tuple[int, int]:
    """Read the selected interpreter's major and minor versions."""
    result = subprocess.run(
        [python, "-I", "-B", "-c", "import json,sys; print(json.dumps(list(sys.version_info[:2])))"],
        capture_output=True,
        text=True,
        check=True,
        timeout=10,
    )
    return tuple(json.loads(result.stdout))


def _probe_gpu(*, verbose: bool = False) -> tuple[str, str]:
    """Distinguish reported devices from a failed or unavailable driver query."""
    executable = shutil.which("nvidia-smi")
    if executable is None:
        return "Not checked", "nvidia-smi is unavailable; GPU and driver visibility could not be established."
    try:
        result = subprocess.run(
            [executable, "--query-gpu=name,driver_version", "--format=csv,noheader"],
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        return "Not checked", f"GPU query unavailable: {error}" if verbose else "NVIDIA driver query unavailable."
    if result.returncode:
        return "Not checked", (
            result.stderr.strip() if verbose and result.stderr.strip() else "NVIDIA driver query failed."
        )
    devices = [line.strip() for line in result.stdout.splitlines() if line.strip()]
    if not devices:
        return "Fail", "The driver reports no NVIDIA GPUs. Check GPU access and driver installation."
    if any(len(line.split(",")) != 2 or not all(part.strip() for part in line.split(",")) for line in devices):
        return "Not checked", "The NVIDIA driver returned an unexpected device report."
    detail = "\n".join(
        f"{name.strip()}; driver {driver.strip()}." for name, driver in (line.split(",") for line in devices)
    )
    if verbose:
        detail += f"\nProbe: {executable} --query-gpu=name,driver_version --format=csv,noheader"
    return "Pass", detail


def _probe_cuda(python: str, environment: dict[str, str], *, verbose: bool = False) -> tuple[str, str]:
    """Run CUDA initialization outside the CLI process with a bounded lifetime."""
    probe = Path(__file__).with_name("_cuda_driver.py")
    try:
        result = subprocess.run(
            [python, "-I", "-B", str(probe)],
            env=environment,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=10,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        return "Not checked", f"Probe unavailable: {error}" if verbose else "Initialization probe unavailable."
    detail = result.stdout.strip() or f"Probe exited with status {result.returncode}."
    if verbose:
        detail += f"\nProbe: {python} -I -B {probe}"
        if result.stderr.strip():
            detail += f"\n{result.stderr.strip()}"
    return "Pass" if result.returncode == 0 else "Warning", detail


def _check_python(
    python: str, required: str | None, label: str, *, missing_status: str = "Not prepared", verbose: bool = False
) -> tuple[str, str, str]:
    """Compare the target python with its release requirement."""
    try:
        version = ".".join(map(str, _probe_python(python)))
    except (OSError, subprocess.SubprocessError, ValueError, TypeError) as error:
        return (
            missing_status,
            label,
            f"Cannot inspect {python}: {error}" if verbose else "Python executable unavailable.",
        )
    status = "Fail" if required and version != required else "Pass"
    detail = f"{version}; requires {required}." if status == "Fail" else f"{version}."
    if verbose:
        detail += f"\nExecutable: {python}"
        if required:
            detail += f"\nRequired version: {required}"
    return status, label, detail


def _check_tools(
    system: tuple[str, ...],
    tools: dict,
    *,
    source: bool,
    environment: dict,
    cmake_minimum: str | None = None,
    verbose: bool = False,
) -> list[tuple[str, str, str]]:
    """Inspect required tool paths without activating or installing a toolchain."""
    rows = []
    for requirement, executable, label in (
        ("cmake", "cmake", "CMake"),
        ("c", "cc", "C compiler"),
        ("cpp", "c++", "C++ compiler"),
    ):
        if requirement not in system:
            continue
        configured = tools.get(requirement)
        path = (
            shutil.which(configured or executable, path=environment.get("PATH")) if configured or not source else None
        )
        if os.name == "nt" and requirement in {"c", "cpp"}:
            compiler = path or shutil.which("cl", path=environment.get("PATH"))
            rows.append(
                (
                    "Not checked",
                    label,
                    (f"{compiler}: " if verbose and compiler else "")
                    + "MSVC activation and Windows SDK were not validated.",
                )
            )
        elif path and requirement == "cmake" and cmake_minimum:
            try:
                result = subprocess.run([path, "--version"], capture_output=True, text=True, check=True, timeout=5)
                version = Version(result.stdout.splitlines()[0].removeprefix("cmake version ").strip())
                detail = (
                    f"{version}; requires >= {cmake_minimum}." if version < Version(cmake_minimum) else f"{version}."
                )
                if verbose:
                    detail += f"\nExecutable: {path}\nMinimum version: {cmake_minimum}"
                rows.append(
                    (
                        "Pass" if version >= Version(cmake_minimum) else "Fail",
                        label,
                        detail,
                    )
                )
            except (OSError, subprocess.SubprocessError, ValueError, IndexError) as error:
                rows.append(
                    (
                        "Not checked",
                        label,
                        f"Cannot check CMake version: {error}" if verbose else "Version unavailable.",
                    )
                )
        elif path:
            rows.append(("Pass", label, path if verbose else f"{Path(path).name} available."))
        elif configured:
            detail = (
                f"Configured executable is missing: {configured}." if verbose else "Configured executable is missing."
            )
            rows.append(("Fail", label, detail + " Rebuild the source libraries."))
        elif source:
            rows.append(("Not prepared", label, "Not configured."))
        else:
            rows.append(("Fail", label, f"{executable} is unavailable in the example environment; install it."))
    return rows


async def diagnose(
    *,
    workspace: Path | None = None,
    source_root: Path | None = None,
    selector: str | None = None,
    config: str = "Release",
    python: str | None = None,
    verbose: bool = False,
) -> list[tuple[str, str, str]]:
    """Return status, check name, and explanation without preparing or acquiring anything.

    Args:
        workspace: Workspace to inspect, or None to detect the current workspace.
        source_root: Explicit source checkout to inspect.
        selector: Example ID, or None for host checks.
        config: Source library build configuration.
        python: Interpreter override for source or unprepared environments.
        verbose: Include paths and probe details.

    Returns:
        Check statuses, names, and details.

    Raises:
        DoctorUsageError: Selected-example diagnostics lack a catalog, the selector is not one example ID, or
            ``config`` overrides a workspace's saved build configuration.
        BackendError: A diagnostic backend fails.
    """
    if workspace is None and source_root is None:
        if (Path.cwd() / "workspace.json").exists():
            workspace = Path.cwd()
        else:
            source_root = find_checkout_root(Path(__file__).resolve().parents[1])
    backend, release, diagnostics, rows = None, None, {}, []
    source = source_root is not None
    if source:
        backend = LocalBackend(source_root, python or sys.executable, config)
        catalog = await backend.discover() if selector else None
        status = await backend._read_json(backend._request("check", diagnostics=True))
        runnable = status.get("runnable_examples")
        if not isinstance(runnable, list) or any(not isinstance(item, str) for item in runnable):
            raise BackendError("Invalid runnable examples in readiness response.")
        diagnostics = status.get("diagnostics", {})
        detail = status["details"] or status["message"]
        if diagnostics.get("build_configured") is False:
            detail = f"{config} library build is not configured."
        if not status["ready"]:
            launcher = ".\\build.bat" if os.name == "nt" else "./build.sh"
            flag = "-d" if config == "Debug" else "-r"
            detail += f"\nFrom the checkout root, run:\n  {launcher} libraries {flag}"
        if verbose:
            detail += f"\nCheckout: {backend.root}"
            if status["details"] and diagnostics.get("build_configured") is False:
                detail += f"\nDetails: {status['details']}"
        rows.append(
            (
                "Pass" if status["ready"] else "Not prepared",
                "Source libraries",
                detail,
            )
        )
    else:
        if workspace is not None and (workspace.expanduser() / "workspace.json").exists():
            if config != "Release":
                raise DoctorUsageError("A workspace uses its saved build configuration; --config cannot override it.")
            backend = WheelBackend.from_workspace(workspace, python or DEFAULT_PYTHON)
            release = backend.release
            catalog = await backend.discover()
        else:
            try:
                release = await load_release()
            except BackendError as error:
                if not isinstance(error.__cause__, FileNotFoundError):
                    raise
            if release:
                catalog = decode_release_catalog(release)
            else:
                catalog = None
            if workspace is not None:
                rows.append(("Not prepared", "Workspace", f"{workspace}: not initialized. Build or run creates it."))
    host = host_platform()
    if source:
        names = {"linux-64": "linux_x86_64", "linux-aarch64": "linux_aarch64", "win-64": "win_amd64"}
        supported = [names.get(item["platform"], item["platform"]) for item in diagnostics.get("platforms", [])]
    else:
        supported = release["platforms"] if release else []
    rows.insert(
        0,
        (
            "Pass" if host in supported else "Fail" if supported else "Not checked",
            "Platform",
            (
                (f"{host} (supported)." if host in supported else f"{host}; supported: {', '.join(supported)}")
                if supported
                else f"{host}; no release support policy available."
            ),
        ),
    )
    if verbose and supported:
        result, label, detail = rows[0]
        rows[0] = result, label, detail + f"\nSupported platforms: {', '.join(supported)}"
    if source and host.startswith("linux_"):
        policy = next((item for item in diagnostics.get("platforms", []) if names.get(item["platform"]) == host), {})
        minimum = policy.get("glibc")
        if minimum:
            libc, version = platform.libc_ver()
            rows.append(
                (
                    (
                        "Pass"
                        if libc == "glibc" and version and Version(version) >= Version(minimum)
                        else "Fail" if libc and version else "Not checked"
                    ),
                    "Linux runtime",
                    f"{libc or 'Unknown libc'} {version}; requires glibc >= {minimum}.",
                )
            )
    example = None
    if selector:
        if catalog is None:
            raise DoctorUsageError("Selected-example diagnostics need a bundled catalog or --source-root.")
        example = next((item for item in catalog.examples if item.id == selector), None)
        if example is None:
            raise DoctorUsageError(f"Doctor requires one example ID, without a named command or series: {selector}")
    tools = diagnostics.get("tools", {})
    required_python = (
        diagnostics.get("system_requirements", {}).get("python_version")
        if source
        else (release["python_version"] if release else None)
    )
    if source:
        interpreter = tools.get("python")
        if interpreter:
            rows.append(
                _check_python(interpreter, required_python, "Example Python", missing_status="Fail", verbose=verbose)
            )
        interpreter = interpreter or sys.executable
    else:
        interpreter = backend.python if backend and backend.state else python or DEFAULT_PYTHON
        if python is None and (not backend or not backend.state) and sys.version_info[:2] == (3, 12):
            interpreter = sys.executable
        rows.append(
            _check_python(
                interpreter,
                required_python,
                "Workspace Python" if backend and backend.state else "Python",
                missing_status="Fail" if backend and backend.state else "Not prepared",
                verbose=verbose,
            )
        )
    check_gpu = example is None
    if example is not None:
        if "gpu" in example.system_requirements:
            check_gpu = True
        environment = backend._environment() if backend else dict(os.environ)
        rows.extend(
            _check_tools(
                example.system_requirements,
                tools,
                source=source,
                environment=environment,
                cmake_minimum=diagnostics.get("system_requirements", {}).get("cmake_minimum_version"),
                verbose=verbose,
            )
        )
        if backend and not source:
            readiness = await backend.check_ready(selector)
            rows.append(
                (
                    "Pass" if readiness.ready else "Fail" if readiness.validation_failed else "Not prepared",
                    "Dependencies",
                    (readiness.details or readiness.message)
                    + (f"\n{readiness.instructions}" if not readiness.ready and readiness.instructions else ""),
                )
            )
        elif not source:
            rows.append(
                ("Not prepared", "Dependencies", "Build or run prepares sources and dependencies in a workspace.")
            )
        else:
            prepared = selector in runnable
            launcher = "isaacsim-cli.bat" if os.name == "nt" else "./isaacsim-cli.sh"
            rows.append(
                (
                    "Pass" if prepared else "Not prepared",
                    "Example preparation",
                    (
                        "Example is prepared."
                        if prepared
                        else (
                            f"Not built for {config}.\nFrom the checkout root, run:\n"
                            f"  {launcher} build --config {config} {selector}"
                        )
                    ),
                )
            )
    if check_gpu:
        gpu_status, gpu_detail = await asyncio.to_thread(_probe_gpu, verbose=verbose)
        rows.append(
            ("Warning" if example is None and gpu_status == "Fail" else gpu_status, "NVIDIA GPU visibility", gpu_detail)
        )
        cuda_status, cuda_detail = await asyncio.to_thread(
            _probe_cuda, interpreter, backend._environment() if backend else dict(os.environ), verbose=verbose
        )
        rows.append((cuda_status, "CUDA driver", cuda_detail))
    rows.append(
        (
            "Not checked",
            "Coverage",
            "Library compatibility, CUDA computation, graphics initialization, hardware capacity, and example execution were not tested.",
        )
    )
    return rows
