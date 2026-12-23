# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Resource lookup remains independent of an installed native simulation stack."""

import importlib.util
import json
import shutil
import subprocess
import sys
import tomllib
from pathlib import Path
from unittest.mock import patch

import pytest

LIBRARIES = Path(__file__).resolve().parents[2]
SOURCE = LIBRARIES / "isaacsim/application_runtime/runtime/python/impl/__init__.py"
spec = importlib.util.spec_from_file_location("runtime_locator", SOURCE)
runtime = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runtime)


@pytest.mark.parametrize("platform, name", [("linux", "electron"), ("win32", "electron.exe")])
def test_runtime_lookup(tmp_path: Path, platform: str, name: str) -> None:
    """Incomplete installs fail clearly; optional texture transport may be absent.

    Args:
        tmp_path: Temporary runtime resource directory.
        platform: Platform whose executable naming is being checked.
        name: Expected executable filename.
    """
    with (
        patch.object(runtime, "files", return_value=tmp_path),
        patch.object(runtime.sys, "platform", platform),
    ):
        with pytest.raises(RuntimeError, match="incomplete"):
            runtime.executable()
        executable = tmp_path / "electron" / name
        executable.parent.mkdir()
        executable.touch()
        assert runtime.executable() == executable
        assert runtime.texture_transport() == tmp_path / "texture_transport.node"


def test_distribution_licenses_match_repository() -> None:
    """Copied package licenses must stay synchronized with the repository license."""
    libraries = SOURCE.parents[5]
    repository = libraries.parents[1]
    for package in ("application", "application_runtime"):
        assert (libraries / "isaacsim" / package / "LICENSE").read_bytes() == (repository / "LICENSE").read_bytes()


def _write_runtime_payload(directory: Path) -> None:
    """Create a complete Electron fixture with the repository's checked notices.

    Args:
        directory: Destination for the runtime fixture.
    """
    package = SOURCE.parents[3]
    required = [
        "chrome_100_percent.pak",
        "chrome_200_percent.pak",
        "icudtl.dat",
        "resources.pak",
        "v8_context_snapshot.bin",
        "locales/en-US.pak",
        "resources/default_app.asar",
    ]
    if sys.platform == "win32":
        required += [
            "electron.exe",
            "ffmpeg.dll",
            "d3dcompiler_47.dll",
            "dxcompiler.dll",
            "dxil.dll",
            "vk_swiftshader.dll",
            "vulkan-1.dll",
            "vk_swiftshader_icd.json",
        ]
    elif sys.platform == "linux":
        required += [
            "electron",
            "chrome_crashpad_handler",
            "chrome-sandbox",
            "libffmpeg.so",
            "libvk_swiftshader.so",
            "libvulkan.so.1",
            "vk_swiftshader_icd.json",
        ]
    else:
        pytest.skip("Runtime wheels support Linux and Windows")
    for name in required:
        path = directory / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b"payload")
    for source, destination in [
        ("Electron-LICENSE.txt", "LICENSE"),
        (
            ("windows/LICENSES.chromium.html" if sys.platform == "win32" else "LICENSES.chromium.html"),
            "LICENSES.chromium.html",
        ),
    ]:
        shutil.copyfile(package / "licenses" / source, directory / destination)
    version = json.loads((package / "package.json").read_text())["electronVersion"]
    (directory / "version").write_text(version)


@pytest.mark.parametrize("damage", [None, "missing", "empty", "default_app"])
def test_runtime_payload_validation(tmp_path: Path, damage: str | None) -> None:
    """Reject incomplete Electron assets even when its version and notices are valid.

    Args:
        tmp_path: Temporary Electron distribution directory.
        damage: Missing or empty asset to simulate, or None for a valid payload.
    """
    runtime_source = SOURCE.parents[3] / "runtime"
    _write_runtime_payload(tmp_path)
    if damage == "default_app":
        (tmp_path / "resources/default_app.asar").unlink()
    elif damage == "missing":
        (tmp_path / "resources.pak").unlink()
    elif damage == "empty":
        (tmp_path / "resources.pak").write_bytes(b"")
    result = subprocess.run(
        [
            "cmake",
            f"-Delectron_dist={tmp_path}",
            "-P",
            str(runtime_source / "VerifyElectronPayload.cmake"),
        ],
        capture_output=True,
        text=True,
    )
    assert (result.returncode == 0) == (damage is None), result.stderr
    if damage:
        assert ("default_app.asar" if damage == "default_app" else "resources.pak") in result.stderr


def test_runtime_wheel_retains_electron_application_loader() -> None:
    """Loose application entry scripts require Electron's default application loader."""
    package = SOURCE.parents[3]
    configuration = tomllib.loads((package / "pyproject.toml").read_text())
    from fnmatch import fnmatch

    loader = "isaacsim/application_runtime/runtime/electron/resources/default_app.asar"
    assert not any(fnmatch(loader, pattern) for pattern in configuration["tool"]["scikit-build"]["wheel"]["exclude"])


def test_install_uses_validated_staged_electron_without_original_distribution(
    tmp_path: Path,
) -> None:
    """Install a restored payload without Pixi, preserving assets, notices, and executable permissions.

    Args:
        tmp_path: Temporary CMake fixture root.
    """
    runtime_source = SOURCE.parents[3] / "runtime"
    original = tmp_path / "original electron"
    original.mkdir()
    _write_runtime_payload(original)
    executable = "electron.exe" if sys.platform == "win32" else "electron"
    (original / executable).chmod(0o755)
    project = tmp_path / "project"
    project.mkdir()
    (project / "CMakeLists.txt").write_text(
        f"""cmake_minimum_required(VERSION 3.28)
project(ElectronStageFixture NONE)
set(ISAACSIM_ENABLE_PYTHON ON)
set(ISAACSIM_ELECTRON_DIST "{original.as_posix()}")
set(ISAACSIM_APPLICATION_TEXTURE_TRANSPORT OFF CACHE BOOL "" FORCE)
set(ISAACSIM_PYTHON_INSTALL_DIR python)
set(ISAACSIM_MODULE_OUTPUT_ROOT "${{CMAKE_BINARY_DIR}}/modules")
include("{(LIBRARIES / "cmake/IsaacSimModuleCore.cmake").as_posix()}")
function(isaacsim_add_python_module)
    file(MAKE_DIRECTORY "${{CMAKE_BINARY_DIR}}/modules/isaacsim.application_runtime.runtime")
    file(WRITE "${{CMAKE_BINARY_DIR}}/modules/isaacsim.application_runtime.runtime/python-package-stage.stamp" "")
    add_custom_target(stage-isaacsim-application_runtime-runtime-python-package)
    set_target_properties(stage-isaacsim-application_runtime-runtime-python-package PROPERTIES
        ISAACSIM_PYTHON_STAGE_STAMP
            "${{CMAKE_BINARY_DIR}}/modules/isaacsim.application_runtime.runtime/python-package-stage.stamp")
    add_custom_target(isaacsim_application_runtime-python-build)
endfunction()
function(isaacsim_get_python_stage_dir result)
    set(${{result}} "${{CMAKE_BINARY_DIR}}/python-stage" PARENT_SCOPE)
endfunction()
add_subdirectory("{runtime_source.as_posix()}" runtime)
""",
        encoding="utf-8",
    )
    build = tmp_path / "build"
    for command in (
        ["cmake", "-S", str(project), "-B", str(build), "-G", "Ninja"],
        [
            "cmake",
            "--build",
            str(build),
            "--target",
            "stage-isaacsim-application-runtime-payload",
        ],
    ):
        result = subprocess.run(command, capture_output=True, text=True, check=False)
        assert result.returncode == 0, result.stdout + result.stderr
    shutil.rmtree(original)
    prefix = tmp_path / "installed"
    staged = build / "python-stage/isaacsim/application_runtime/runtime/electron"
    build_files = {
        ".source_info.json",
        "build_env.bat",
        "build_env.sh",
        "conda_build.bat",
        "conda_build.log",
        "conda_build.sh",
    }
    for name in build_files:
        (staged / name).write_bytes(b"generated build file")
    install = [
        "cmake",
        "--install",
        str(build),
        "--prefix",
        str(prefix),
        "--component",
        "isaacsim_application_runtime-python",
    ]
    result = subprocess.run(install, capture_output=True, text=True, check=False)
    assert result.returncode == 0, result.stdout + result.stderr
    installed = prefix / "python/isaacsim/application_runtime/runtime/electron"
    for name in build_files:
        assert not (installed / name).exists()
    for source in staged.rglob("*"):
        if source.is_file() and source.name not in build_files:
            assert (installed / source.relative_to(staged)).read_bytes() == source.read_bytes()
    if sys.platform != "win32":
        assert (installed / executable).stat().st_mode & 0o111 == 0o111
    assert (installed / "ELECTRON-LICENSES.txt").read_bytes() == (runtime_source / "ELECTRON-LICENSES.txt").read_bytes()
    for name, damage in (
        ("resources.pak", b""),
        ("LICENSE", b"changed notice"),
        ("version", b"0.0.0"),
    ):
        damaged = staged / name
        saved = damaged.read_bytes()
        damaged.write_bytes(damage)
        result = subprocess.run(install, capture_output=True, text=True, check=False)
        assert result.returncode != 0, name
        damaged.write_bytes(saved)
