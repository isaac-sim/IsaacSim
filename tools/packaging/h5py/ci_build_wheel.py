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

"""Build and test a native h5py wheel for GitLab CI without publishing it."""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile
import urllib.request
from pathlib import Path

RECIPE = Path(__file__).resolve().parent
HDF5_URL = "https://github.com/HDFGroup/hdf5/releases/download/2.3.0/hdf5-2.3.0.tar.gz"
H5PY_URL = (
    "https://files.pythonhosted.org/packages/db/33/"
    "acd0ce6863b6c0d7735007df01815403f5589a21ff8c2e1ee2587a38f548/h5py-3.16.0.tar.gz"
)
ZLIB_REPOSITORY = "https://github.com/madler/zlib.git"
ZLIB_TAG = "v1.3.2"
ZLIB_COMMIT = "da607da739fa6047df13e66a2af6b8bec7c2a498"


def _download(url: str, directory: Path) -> Path:
    """Download the source archive into the temporary build directory.

    Args:
        url: HTTPS URL for the source archive.
        directory: Directory in which to save the archive.

    Returns:
        Path to the downloaded archive.
    """
    path = directory / url.rsplit("/", 1)[-1]
    with urllib.request.urlopen(url, timeout=60) as response, path.open("wb") as stream:
        shutil.copyfileobj(response, stream)
    return path


def _run(command: list[str | Path], env: dict[str, str]) -> None:
    """Run a build command and require a successful exit.

    Args:
        command: Executable and its arguments.
        env: Environment to pass to the command.

    Raises:
        subprocess.CalledProcessError: The command exits unsuccessfully.
    """
    subprocess.run(command, env=env, check=True)


def _venv(path: Path, env: dict[str, str]) -> Path:
    """Create a separate Python environment for one build or validation stage.

    Args:
        path: Location for the new environment.
        env: Environment variables for the creation command.

    Returns:
        Path to the new environment's Python executable.
    """
    interpreter = path / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
    _run([sys.executable, "-m", "venv", "--without-pip", path], env)
    return interpreter


def _install(interpreter: Path, env: dict[str, str], *args: str | Path) -> None:
    """Install wheels or requirements into the selected Python environment.

    Args:
        interpreter: Python executable in the target environment.
        env: Environment variables for pip.
        *args: Arguments to pass to pip install.
    """
    _run([sys.executable, "-m", "pip", "--isolated", "--python", interpreter, "install", *args], env)


def _windows_toolchain(env: dict[str, str]) -> None:
    """Configure the environment for the pinned x64 MSVC toolchain.

    Args:
        env: Build environment to update with the compiler and SDK paths.

    Raises:
        ValueError: The Packman MSVC package does not contain exactly one x64 compiler.
        FileNotFoundError: The pinned Packman Windows SDK is incomplete.
    """
    host_deps = RECIPE.parents[2] / "_build/host-deps"
    (compiler,) = (host_deps / "msvc/VC/Tools/MSVC").glob("*/bin/Hostx64/x64/cl.exe")
    msvc = compiler.parents[3]
    sdk = host_deps / "winsdk"
    sdk_include = sdk / "include"
    sdk_lib = sdk / "lib"
    sdk_bin = sdk / "bin/x64"
    if not (sdk_include / "um/Windows.h").is_file() or not (sdk_bin / "rc.exe").is_file():
        raise FileNotFoundError(f"Expected the Packman Windows SDK under {sdk}")

    env["INCLUDE"] = os.pathsep.join(
        str(p) for p in [msvc / "include", *(sdk_include / s for s in ("ucrt", "shared", "um"))]
    )
    env["LIB"] = os.pathsep.join(str(p) for p in (msvc / "lib/x64", sdk_lib / "ucrt/x64", sdk_lib / "um/x64"))
    env["PATH"] = os.pathsep.join((str(compiler.parent), str(sdk_bin), env["PATH"]))
    env.update(CMAKE_GENERATOR="Ninja", DISTUTILS_USE_SDK="1", MSSdk="1")


def _checkout_zlib(directory: Path, env: dict[str, str]) -> Path:
    """Check out zlib only after verifying the pinned upstream revision.

    Args:
        directory: Temporary directory for the source checkout.
        env: Environment for Git.

    Returns:
        Path to the verified source checkout.

    Raises:
        ValueError: The fetched tag does not resolve to the pinned commit.
    """
    source = directory / "zlib-source"
    _run(
        [
            "git",
            "-c",
            "fetch.fsckObjects=true",
            "clone",
            "--quiet",
            "--no-checkout",
            "--no-tags",
            "--depth=1",
            "--branch",
            ZLIB_TAG,
            ZLIB_REPOSITORY,
            source,
        ],
        env,
    )
    head = subprocess.check_output(["git", "-C", source, "rev-parse", "HEAD"], env=env, text=True).strip()
    if head != ZLIB_COMMIT:
        raise ValueError(f"zlib tag {ZLIB_TAG} resolved to {head}, expected {ZLIB_COMMIT}")
    _run(["git", "-C", source, "-c", "core.autocrlf=false", "checkout", "--quiet", "--detach", ZLIB_COMMIT], env)
    return source


def _build_zlib(directory: Path, env: dict[str, str]) -> list[str | Path]:
    """Build the shared zlib library for the Windows h5py wheel.

    Args:
        directory: Temporary directory for verified zlib sources and build outputs.
        env: Environment configured for the native Windows toolchain.

    Returns:
        Wheel recipe arguments pointing to the zlib installation and license.

    Raises:
        ValueError: The upstream zlib tag fails revision verification.
    """
    source = _checkout_zlib(directory, env)
    build = directory / "zlib-build"
    prefix = directory / "zlib"
    _run(
        [
            "cmake",
            "-S",
            source,
            "-B",
            build,
            "-DCMAKE_BUILD_TYPE=Release",
            f"-DCMAKE_INSTALL_PREFIX={prefix}",
            "-DZLIB_BUILD_TESTING=OFF",
            "-DZLIB_BUILD_STATIC=OFF",
        ],
        env,
    )
    _run(["cmake", "--build", build, "--target", "install", "--parallel", "4"], env)
    return ["--zlib-root", prefix, "--zlib-license", source / "LICENSE"]


def _build(directory: Path, output: Path) -> Path:
    """Build a repaired wheel and test it in a separate Python environment.

    Args:
        directory: Temporary directory for source archives and build files.
        output: Directory for the wheel, build manifest, and validation log.

    Returns:
        Path to the repaired wheel after the validation checks pass.
    """
    clean_env = os.environ.copy()
    for key in ("PYTHONPATH", "LD_LIBRARY_PATH"):
        clean_env.pop(key, None)
    build_env = clean_env.copy()
    interpreter = _venv(directory / "build-venv", clean_env)
    _install(interpreter, clean_env, "-r", RECIPE / "requirements-build.txt", "-r", RECIPE / "requirements-repair.txt")
    build_env["PATH"] = os.pathsep.join((str(interpreter.parent), build_env["PATH"]))
    windows_args = []
    if os.name == "nt":
        _install(interpreter, clean_env, "cmake==3.31.10", "ninja==1.11.1.4")
        _windows_toolchain(build_env)
        windows_args = _build_zlib(directory, build_env)

    _run(
        [
            interpreter,
            RECIPE / "build_wheel.py",
            "--hdf5-source",
            _download(HDF5_URL, directory),
            "--h5py-source",
            _download(H5PY_URL, directory),
            "--work-dir",
            directory / "candidate",
            *windows_args,
        ],
        build_env,
    )
    (candidate,) = (directory / "candidate").glob("*/manifest.json")
    details = json.loads(candidate.read_text(encoding="utf-8"))
    wheel = candidate.parent / "repaired" / details["wheel"]
    validation_manifest = wheel.with_name(candidate.name)
    shutil.copyfile(candidate, validation_manifest)

    interpreter = _venv(directory / "test-venv", clean_env)
    _install(interpreter, clean_env, wheel, "numpy==2.2.6", "pytest==9.0.3")
    with (output / "validation.log").open("w", encoding="utf-8") as log:
        for args in (
            (RECIPE / "validate_wheel.py", validation_manifest),
            ("-m", "pytest", "--pyargs", "h5py", "-m", "not mpi and not network", "-q"),
        ):
            process = subprocess.run([interpreter, "-u", *args], env=clean_env, stdout=log, stderr=subprocess.STDOUT)
            log.flush()
            if process.returncode:
                print((output / "validation.log").read_text(encoding="utf-8", errors="replace"))
                process.check_returncode()
    # GitLab retains the artifact directory on failure so the logs stay available.
    artifact_wheel = output / wheel.name
    shutil.copyfile(wheel, artifact_wheel)
    shutil.copyfile(candidate, output / candidate.name)
    return artifact_wheel


def main() -> None:
    """Build and validate a wheel for the current CI runner platform."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    output = parser.parse_args().output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    # Cython includes the absolute source path in MSVC build output names.
    # Use the runner's short checkout path to stay within Windows path limits.
    temp_root = Path.cwd() if os.name == "nt" else None
    with tempfile.TemporaryDirectory(prefix="h5-", dir=temp_root) as work:
        directory = Path(work)
        try:
            wheel = _build(directory, output)
            print(f"Validated {wheel.name}")
        finally:
            for log in (directory / "candidate").glob("*/build.log"):
                shutil.copyfile(log, output / log.name)


if __name__ == "__main__":
    main()
