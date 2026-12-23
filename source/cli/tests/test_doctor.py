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

"""Check diagnostics against target requirements without preparing an environment."""

from __future__ import annotations

import ctypes
import json
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock

import pytest
from isaacsim_cli import main as cli
from isaacsim_cli.core import _cuda_driver, doctor, wheels
from isaacsim_cli.core.backend import BackendError, LocalBackend
from isaacsim_cli.core.models import Catalog, Example, Readiness
from rich.console import Console


@pytest.fixture
def bundled_release(release: tuple[Path, Path], monkeypatch: pytest.MonkeyPatch) -> dict:
    """Supply a real generated catalog without reading installed package data.

    Args:
        release: Source checkout and generated release file.
        monkeypatch: Isolate catalog and host probes.

    Returns:
        Generated release metadata.
    """
    document = json.loads(release[1].read_text())

    async def load_release() -> dict:
        return document

    monkeypatch.setattr(doctor, "load_release", load_release)
    monkeypatch.setattr(doctor, "_probe_python", lambda executable: (3, 12))
    monkeypatch.setattr(doctor, "_probe_cuda", lambda *args, **kwargs: ("Pass", "Initialized; 1 device available."))
    return document


@pytest.mark.parametrize(
    ("name", "supported"),
    [
        ("linux-x86_64", True),
        ("linux-aarch64", True),
        ("win-amd64", True),
        ("win-arm64", False),
        ("macosx-14.0-arm64", False),
    ],
)
async def test_fresh_workspace_uses_release_platform_policy(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    bundled_release: dict,
    name: str,
    supported: bool,
) -> None:
    """Fresh workspace uses release platform policy.

    Args:
        tmp_path: Temporary workspace root.
        monkeypatch: Isolate host and environment probes.
        bundled_release: Generated release catalog.
        name: Interpreter platform under test.
        supported: Supported under test.
    """
    monkeypatch.setattr(wheels.sysconfig, "get_platform", lambda: name)
    destination = tmp_path / "not-created"
    rows = await doctor.diagnose(workspace=destination, selector="alpha")
    assert any(status == "Fail" for status, _, _ in rows) is not supported
    assert any(status == "Not prepared" for status, _, _ in rows)
    assert not destination.exists()


async def test_python_and_gpu_checks_follow_selected_example(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    bundled_release: dict,
) -> None:
    """Python and gpu checks follow selected example.

    Args:
        tmp_path: Temporary workspace root.
        monkeypatch: Isolate host and environment probes.
        bundled_release: Generated release catalog.
    """
    monkeypatch.setattr(doctor, "host_platform", lambda: "linux_x86_64")
    monkeypatch.setattr(doctor, "_probe_python", lambda executable: (3, 11))
    gpu_calls = []
    cuda_calls = []
    monkeypatch.setattr(
        doctor, "_probe_cuda", lambda *args, **kwargs: cuda_calls.append(args) or ("Warning", "CUDA error")
    )
    monkeypatch.setattr(doctor, "_probe_gpu", lambda **kwargs: gpu_calls.append(True) or ("Fail", "No GPU"))
    rows = await doctor.diagnose(workspace=tmp_path / "new", selector="alpha")
    assert any(status == "Fail" and "python" in label.lower() for status, label, _ in rows)
    assert not gpu_calls
    assert not cuda_calls
    bundled_release["examples"][0]["system_requirements"].append("gpu")
    rows = await doctor.diagnose(workspace=tmp_path / "new", selector="alpha")
    assert gpu_calls
    assert cuda_calls
    assert ("Warning", "CUDA driver", "CUDA error") in rows
    assert any(status == "Fail" and "gpu" in label.lower() for status, label, _ in rows)


async def test_doctor_uses_validated_catalog_capabilities(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    bundled_release: dict,
) -> None:
    """Use decoded capabilities of the discovered example.

    Args:
        tmp_path: Temporary workspace root.
        monkeypatch: Isolate host and environment probes.
        bundled_release: Generated release catalog.
    """
    example = Example("alpha", "Alpha", "", "alpha", "none", "python", system_requirements=("gpu",))

    async def discover() -> Catalog:
        return Catalog((example,))

    async def check_ready(selector: str) -> Readiness:
        return Readiness(False)

    (tmp_path / "workspace.json").write_text("{}")
    backend = SimpleNamespace(
        root=tmp_path,
        release=bundled_release,
        state=None,
        worker=tmp_path / "absent",
        discover=discover,
        check_ready=check_ready,
        _environment=dict,
    )
    monkeypatch.setattr(doctor.WheelBackend, "from_workspace", lambda *args: backend)
    monkeypatch.setattr(doctor, "_probe_gpu", lambda **kwargs: ("Fail", "No GPU"))
    rows = await doctor.diagnose(workspace=tmp_path, selector="alpha")
    assert ("Fail", "NVIDIA GPU visibility", "No GPU") in rows
    assert not any(label == "Example requirements" for _, label, _ in rows)


@pytest.mark.parametrize("selector", ["missing", "alpha:named", "series"])
async def test_doctor_rejects_non_example_selectors(
    tmp_path: Path,
    bundled_release: dict,
    selector: str,
) -> None:
    """Doctor rejects non example selectors.

    Args:
        tmp_path: Temporary workspace root.
        bundled_release: Generated release catalog.
        selector: Selector under test.
    """
    bundled_release["series"].append(
        {"id": "series", "title": "Series", "summary": "", "steps": [{"example": "alpha", "level": "beginner"}]}
    )
    with pytest.raises(BackendError, match="Doctor requires one example ID"):
        await doctor.diagnose(workspace=tmp_path / "new", selector=selector)


async def test_malformed_workspace_is_an_error(tmp_path: Path) -> None:
    """Malformed workspace is an error.

    Args:
        tmp_path: Temporary workspace root.
    """
    (tmp_path / "workspace.json").write_text("not json")
    with pytest.raises(BackendError, match="Cannot read .*workspace.json"):
        await doctor.diagnose(workspace=tmp_path)


async def test_host_checks_work_without_catalog_but_selected_example_needs_metadata(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Host checks work without catalog but selected example needs metadata.

    Args:
        tmp_path: Temporary workspace root.
        monkeypatch: Isolate host and environment probes.
    """

    async def load_release() -> dict:
        raise BackendError("No bundled catalog") from FileNotFoundError()

    monkeypatch.setattr(doctor, "load_release", load_release)
    monkeypatch.setattr(doctor, "_probe_python", lambda executable: (3, 12))
    monkeypatch.setattr(doctor, "_probe_cuda", lambda *args, **kwargs: ("Pass", "Initialized; 1 device available."))
    assert await doctor.diagnose(workspace=tmp_path / "new")
    with pytest.raises(BackendError, match="catalog"):
        await doctor.diagnose(workspace=tmp_path / "new", selector="alpha")


@pytest.mark.parametrize(
    ("output", "returncode", "expected"),
    [
        ("NVIDIA GPU, 600.00", 0, "Pass"),
        ("", 0, "Fail"),
        ("", 1, "Not checked"),
        ("unusable", 0, "Not checked"),
    ],
)
def test_gpu_probe_distinguishes_no_devices_from_query_failure(
    monkeypatch: pytest.MonkeyPatch,
    output: str,
    returncode: int,
    expected: str,
) -> None:
    """Gpu probe distinguishes no devices from query failure.

    Args:
        monkeypatch: Isolate host and environment probes.
        output: Output under test.
        returncode: Returncode under test.
        expected: Expected under test.
    """
    monkeypatch.setattr(doctor.shutil, "which", lambda executable: "/nvidia-smi")
    monkeypatch.setattr(
        doctor.subprocess,
        "run",
        lambda *args, **kwargs: SimpleNamespace(
            stdout=output,
            stderr="Query failed",
            returncode=returncode,
        ),
    )
    assert doctor._probe_gpu()[0] == expected


@pytest.mark.parametrize(
    ("system", "version", "expected"),
    [("cmake", "3.25.0", "Fail"), ("cmake", "3.26.0", "Pass"), ("cpp", None, "Not checked")],
)
def test_native_tool_checks_versions_and_windows_activation(
    monkeypatch: pytest.MonkeyPatch,
    system: str,
    version: str | None,
    expected: str,
) -> None:
    """Native tool checks versions and windows activation.

    Args:
        monkeypatch: Isolate host and environment probes.
        system: System under test.
        version: Version under test.
        expected: Expected under test.
    """
    monkeypatch.setattr(doctor.shutil, "which", lambda *args, **kwargs: "/tool")
    monkeypatch.setattr(
        doctor.subprocess, "run", lambda *args, **kwargs: SimpleNamespace(stdout=f"cmake version {version}\n")
    )
    if system == "cpp":
        monkeypatch.setattr(doctor.os, "name", "nt")
    rows = doctor._check_tools((system,), {}, source=False, environment={}, cmake_minimum="3.26")
    assert rows[0][0] == expected


@pytest.mark.parametrize(
    ("libc_version", "runtime_status"), [(None, None), ("2.34", "Fail"), ("2.35", "Pass"), ("", "Not checked")]
)
async def test_source_uses_configured_tools_and_python(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    libc_version: str | None,
    runtime_status: str | None,
) -> None:
    """Source uses configured tools and python.

    Args:
        tmp_path: Temporary workspace root.
        monkeypatch: Isolate host and environment probes.
        libc_version: Libc version under test.
        runtime_status: Runtime status under test.
    """
    runner = tmp_path / "source/cli/core/_worker.py"
    runner.parent.mkdir(parents=True)
    runner.touch()
    example = Example("native", "Native", "", "native", "cmake", "native", system_requirements=("cmake", "cpp"))

    async def discover(self: LocalBackend) -> Catalog:
        return Catalog((example,))

    async def read_json(self: LocalBackend, request: Any) -> dict:
        if request.operation == "requirements":
            return {"cpp_packages": [{"name": "fixture"}]}
        assert request.operation == "check"
        return {
            "ready": True,
            "runnable_examples": ["native"],
            "message": "Ready",
            "details": "",
            "instructions": "",
            "diagnostics": {
                "tools": {"python": sys.executable, "cmake": sys.executable, "cpp": sys.executable},
                "system_requirements": {"python_version": "3.12"},
                "platforms": [{"platform": "linux-64", **({"glibc": "2.35"} if libc_version is not None else {})}],
            },
        }

    inspected = []
    monkeypatch.setattr(doctor.LocalBackend, "discover", discover)
    monkeypatch.setattr(doctor.LocalBackend, "_read_json", read_json)
    monkeypatch.setattr(doctor, "host_platform", lambda: "linux_x86_64")
    monkeypatch.setattr(doctor.platform, "libc_ver", lambda: ("glibc", libc_version or ""))
    monkeypatch.setattr(doctor, "_probe_python", lambda executable: inspected.append(executable) or (3, 12))
    monkeypatch.setenv("PATH", "")
    rows = await doctor.diagnose(source_root=tmp_path, selector="native")
    assert inspected == [sys.executable]
    assert all(status == "Pass" for status, label, _ in rows if label in {"CMake", "Example Python"})
    assert next(status for status, label, _ in rows if label == "C++ compiler") == (
        "Not checked" if os.name == "nt" else "Pass"
    )
    assert next((status for status, label, _ in rows if label == "Linux runtime"), None) == runtime_status


@pytest.mark.parametrize(("validation_failed", "active"), [(False, False), (True, False), (False, True)])
async def test_workspace_preserves_readiness_validation_failures(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    bundled_release: dict,
    validation_failed: bool,
    active: bool,
) -> None:
    """Workspace preserves readiness validation failures.

    Args:
        tmp_path: Temporary workspace root.
        monkeypatch: Isolate host and environment probes.
        bundled_release: Generated release catalog.
        validation_failed: Validation failed under test.
        active: Active under test.
    """
    (tmp_path / "workspace.json").write_text("{}")
    example = Example("alpha", "Alpha", "", "alpha", "none", "python", system_requirements=("python",))

    async def discover() -> Catalog:
        return Catalog((example,))

    async def check_ready(selector: str) -> Readiness:
        return Readiness(False, "Missing dependency", validation_failed=validation_failed)

    backend = SimpleNamespace(
        release=bundled_release,
        state={"environment": "active"} if active else None,
        python="missing-python",
        worker=tmp_path / "absent-worker",
        discover=discover,
        check_ready=check_ready,
        _environment=dict,
    )
    monkeypatch.setattr(doctor.WheelBackend, "from_workspace", lambda *args: backend)
    if active:

        def probe(executable: str) -> tuple[int, int]:
            raise FileNotFoundError(executable)

        monkeypatch.setattr(doctor, "_probe_python", probe)
    rows = await doctor.diagnose(workspace=tmp_path, selector="alpha")
    assert ("Fail" if validation_failed else "Not prepared", "Dependencies", "Missing dependency") in rows
    if active:
        assert next(status for status, label, _ in rows if label == "Workspace Python") == "Fail"


@pytest.mark.parametrize(
    ("status", "exit_code"), [("Pass", 0), ("Not prepared", 0), ("Not checked", 0), ("Warning", 0), ("Fail", 1)]
)
def test_cli_reports_diagnostic_result(
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    status: str,
    exit_code: int,
) -> None:
    """Cli reports diagnostic result.

    Args:
        monkeypatch: Isolate host and environment probes.
        capsys: Captured standard streams.
        status: Status under test.
        exit_code: Exit code under test.
    """

    async def diagnose(**kwargs: Any) -> list[tuple[str, str, str]]:
        return [
            (status, "GPU", "Diagnostic detail [literal]\n  example --option '[literal]'"),
            ("Not checked", "Coverage", "Execution was not tested."),
        ]

    monkeypatch.setattr(doctor, "diagnose", diagnose)
    assert cli.main(["doctor"]) == exit_code
    output = capsys.readouterr().out
    label = {"Pass": "Passed", "Fail": "Failed"}.get(status, status)
    assert f"{label} — GPU:" in output
    assert "Diagnostic detail [literal]" in output
    assert "example --option '[literal]'" in output
    assert "Scope: Execution was not tested." in output
    assert "Coverage:" not in output
    assert "\x1b" not in output


def test_doctor_orders_findings_before_scope(
    capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    """Preserve ordering and complete recovery commands on a narrow console.

    Args:
        capsys: Captured diagnostic output.
        monkeypatch: Console replacement helper.
    """
    monkeypatch.setattr(cli, "_console", lambda: Console(width=28, force_terminal=False))
    cli._print_doctor(
        [
            ("Pass", "Python", "3.12."),
            ("Not prepared", "Dependencies", "Missing.\nRun:\n  isaacsim-cli build hello_world.cpp"),
            ("Fail", "C++ compiler", "Unavailable."),
            ("Not checked", "Coverage", "Execution was not tested."),
        ],
        "hello_world.cpp",
    )
    output = capsys.readouterr().out
    assert "Doctor: hello_world.cpp" in output
    assert output.index("Failed") < output.index("Not prepared") < output.index("Passed") < output.index("Scope:")
    assert "\n    Run:\n      isaacsim-cli build hello_world.cpp" in output
    assert "Scope: Execution was not tested." in output


@pytest.mark.parametrize("configured", [False, True])
async def test_source_build_reason_is_preserved_with_one_recovery_command(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    configured: bool,
) -> None:
    """Source build reason is preserved with one recovery command.

    Args:
        tmp_path: Temporary workspace root.
        monkeypatch: Isolate host and environment probes.
        configured: Configured under test.
    """
    runner = tmp_path / "source/cli/core/_worker.py"
    runner.parent.mkdir(parents=True)
    runner.touch()

    async def read_json(self: LocalBackend, *args: Any, **kwargs: Any) -> dict:
        return {
            "ready": False,
            "runnable_examples": [],
            "message": "Build is not ready",
            "details": "Library sources changed",
            "instructions": "Old instructions",
            "diagnostics": {"build_configured": configured},
        }

    monkeypatch.setattr(doctor.LocalBackend, "_read_json", read_json)
    monkeypatch.setattr(doctor, "_probe_cuda", lambda *args, **kwargs: ("Pass", "Initialized"))
    rows = await doctor.diagnose(source_root=tmp_path, config="Debug")
    assert not any(label in {"Developer Python", "Example Python"} for _, label, _ in rows)
    detail = next(detail for _, label, detail in rows if label == "Source libraries")
    assert ("Library sources changed" if configured else "Debug library build is not configured.") in detail
    assert detail.count("build.") == 1
    assert "-d" in detail
    assert "Old instructions" not in detail


@pytest.mark.parametrize(
    ("probe_status", "reported_status"), [("Pass", "Pass"), ("Fail", "Warning"), ("Not checked", "Not checked")]
)
async def test_general_doctor_checks_gpu_without_requiring_it(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    bundled_release: dict,
    probe_status: str,
    reported_status: str,
) -> None:
    """General doctor checks gpu without requiring it.

    Args:
        tmp_path: Temporary workspace root.
        monkeypatch: Isolate host and environment probes.
        bundled_release: Generated release catalog.
        probe_status: Probe status under test.
        reported_status: Reported status under test.
    """
    calls = []
    monkeypatch.setattr(
        doctor, "_probe_gpu", lambda **kwargs: calls.append(kwargs) or (probe_status, "Device evidence")
    )
    rows = await doctor.diagnose(workspace=tmp_path / "new", verbose=True)
    assert (reported_status, "NVIDIA GPU visibility", "Device evidence") in rows
    assert calls == [{"verbose": True}]


def test_python_output_keeps_paths_and_matching_requirement_in_verbose_mode(monkeypatch: pytest.MonkeyPatch) -> None:
    """Python output keeps paths and matching requirement in verbose mode.

    Args:
        monkeypatch: Isolate host and environment probes.
    """
    monkeypatch.setattr(doctor, "_probe_python", lambda executable: (3, 12))
    assert doctor._check_python("/fixture/python", "3.12", "Python") == ("Pass", "Python", "3.12.")
    detail = doctor._check_python("/fixture/python", "3.12", "Python", verbose=True)[2]
    assert "/fixture/python" in detail and "Required version: 3.12" in detail
    monkeypatch.setattr(doctor, "_probe_python", lambda executable: (3, 11))
    assert doctor._check_python("/fixture/python", "3.12", "Python") == ("Fail", "Python", "3.11; requires 3.12.")


@pytest.mark.parametrize(("init_error", "devices", "expected"), [(0, 1, 0), (0, 0, 1), (100, 0, 1), (803, 1, 1)])
def test_cuda_child_initialization_and_device_query(
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    init_error: int,
    devices: int,
    expected: int,
) -> None:
    """Cuda child initialization and device query.

    Args:
        monkeypatch: Isolate host and environment probes.
        capsys: Captured standard streams.
        init_error: Init error under test.
        devices: Devices under test.
        expected: Expected under test.
    """
    monkeypatch.delenv("CUDA_VISIBLE_DEVICES", raising=False)

    def write_count(pointer: Any) -> int:
        ctypes.cast(pointer, ctypes.POINTER(ctypes.c_int)).contents.value = devices
        return 0

    def write_error(result: int, pointer: Any) -> int:
        ctypes.cast(pointer, ctypes.POINTER(ctypes.c_char_p)).contents.value = (
            b"CUDA_ERROR_NO_DEVICE" if result == 100 else b"CUDA_ERROR_SYSTEM_DRIVER_MISMATCH"
        )
        return 0

    driver = SimpleNamespace(
        cuInit=Mock(return_value=init_error),
        cuDeviceGetCount=Mock(side_effect=write_count),
        cuGetErrorName=Mock(side_effect=write_error),
    )
    monkeypatch.setattr(_cuda_driver.ctypes, "CDLL", lambda name: driver)
    monkeypatch.setattr(_cuda_driver.ctypes, "WinDLL", lambda name: driver, raising=False)
    assert _cuda_driver.main() == expected
    output = capsys.readouterr()
    if init_error == 100:
        assert "CUDA_ERROR_NO_DEVICE" in output.err
        assert "CUDA-based GPU workloads cannot run" in output.out
    elif init_error:
        assert "CUDA_ERROR_SYSTEM_DRIVER_MISMATCH" in output.err
        assert "CUDA-based GPU workloads may fail to start" in output.out
    elif not devices:
        assert "CUDA-based GPU workloads cannot run" in output.out
    else:
        assert f"{devices} device" in output.out
    assert driver.cuDeviceGetCount.call_count == (0 if init_error else 1)


@pytest.mark.parametrize(("returncode", "expected"), [(0, "Pass"), (1, "Warning")])
def test_cuda_probe_is_bounded_and_uses_selected_environment(
    monkeypatch: pytest.MonkeyPatch,
    returncode: int,
    expected: str,
) -> None:
    """Cuda probe is bounded and uses selected environment.

    Args:
        monkeypatch: Isolate host and environment probes.
        returncode: Returncode under test.
        expected: Expected under test.
    """
    environment = {"CUDA_VISIBLE_DEVICES": "0"}

    def run(command: list[str], **kwargs: Any) -> SimpleNamespace:
        assert command[:3] == ["target-python", "-I", "-B"]
        assert kwargs["timeout"] == 10 and kwargs["env"] is environment
        return SimpleNamespace(
            returncode=returncode, stdout="CUDA evidence", stderr="CUDA_ERROR_NO_DEVICE" if returncode else ""
        )

    monkeypatch.setattr(doctor.subprocess, "run", run)
    assert doctor._probe_cuda("target-python", environment) == (expected, "CUDA evidence")
    if returncode:
        assert "CUDA_ERROR_NO_DEVICE" in doctor._probe_cuda("target-python", environment, verbose=True)[1]


def test_cuda_probe_timeout_is_not_checked(monkeypatch: pytest.MonkeyPatch) -> None:
    """Cuda probe timeout is not checked.

    Args:
        monkeypatch: Isolate host and environment probes.
    """

    def run(*args: Any, **kwargs: Any) -> None:
        raise subprocess.TimeoutExpired("CUDA probe", 10)

    monkeypatch.setattr(doctor.subprocess, "run", run)
    assert doctor._probe_cuda("target-python", {})[0] == "Not checked"


@pytest.mark.parametrize("error", [BackendError("Backend failure"), OSError("Filesystem failure")])
def test_doctor_operational_failure_exits_one(monkeypatch, capsys, error):
    async def diagnose(**kwargs):
        raise error

    monkeypatch.setattr(doctor, "diagnose", diagnose)
    assert cli.main(["doctor"]) == 1
    captured = capsys.readouterr()
    assert str(error) in captured.err
    assert "usage:" not in captured.err


def test_doctor_usage_error_exits_two(monkeypatch, capsys):
    async def diagnose(**kwargs):
        raise doctor.DoctorUsageError("invalid doctor selection")

    monkeypatch.setattr(doctor, "diagnose", diagnose)
    with pytest.raises(SystemExit) as result:
        cli.main(["doctor", "example"])
    assert result.value.code == 2
    assert "invalid doctor selection" in capsys.readouterr().err
