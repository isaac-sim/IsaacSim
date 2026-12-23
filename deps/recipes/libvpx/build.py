# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Build the pinned Windows VP8 encoder using libvpx's Visual Studio project."""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from source.libraries.build_resources import resolve_jobs  # noqa: E402
from source.libraries.tools.build import ensure_windows_msvc_environment  # noqa: E402


def main() -> None:
    """Build and install the static VP8 library, public headers, and licenses."""
    ensure_windows_msvc_environment()
    source = Path(os.environ["SRC_DIR"])
    prefix = Path(os.environ["PREFIX"]) / "Library"
    build_prefix = Path(os.environ["BUILD_PREFIX"])
    msys_bin = build_prefix / "Library" / "usr" / "bin"
    os.environ["PATH"] = str(msys_bin) + os.pathsep + os.environ["PATH"]
    bash = msys_bin / "bash.exe"
    build = source / "build"
    build.mkdir(exist_ok=True)
    subprocess.run(
        [
            str(bash),
            "--noprofile",
            "--norc",
            (source / "configure").as_posix(),
            "--target=x86_64-win64-vs17",
            "--enable-external-build",
            "--as=nasm",
            "--disable-examples",
            "--disable-tools",
            "--disable-docs",
            "--disable-unit-tests",
            "--disable-vp9",
            "--disable-vp8-decoder",
            "--enable-realtime-only",
            "--disable-postproc",
            "--disable-vp9-postproc",
            "--disable-libyuv",
            "--disable-webm-io",
            # MSBuild's Release project selects MaxSpeed; omit GCC-only probe flags.
            "--disable-optimizations",
        ],
        cwd=build,
        check=True,
    )
    subprocess.run([str(bash), "--noprofile", "--norc", "-c", "make vpx.vcxproj"], cwd=build, check=True)
    msbuild = shutil.which("msbuild.exe")
    if msbuild is None:
        msbuild = str(Path(os.environ["VSINSTALLDIR"]) / "MSBuild" / "Current" / "Bin" / "MSBuild.exe")
    for variable in ("IPP_RUNNER_CPU_REQUEST", "IPP_RUNNER_CPU_LIMIT", "OMNI_REPO_BUILD_JOBS"):
        if os.environ.get(variable) == "":
            del os.environ[variable]
    backend_jobs = os.environ.get("CPU_COUNT")
    jobs = resolve_jobs(int(backend_jobs) if backend_jobs is not None else None)
    subprocess.run(
        [
            msbuild,
            "vpx.sln",
            "/p:Configuration=Release",
            "/p:Platform=x64",
            # MSBuild cannot discover the unregistered Packman toolchain. Keep the activated
            # SDK environment and pin compiler properties that its C++ targets overwrite.
            "/p:UseEnv=true",
            f"/p:VCToolsInstallDir={Path(os.environ['VCToolsInstallDir']).as_posix().rstrip('/')}/",
            f"/p:VCToolsVersion={os.environ['VCToolsVersion']}",
            f"/m:{jobs}",
        ],
        cwd=build,
        check=True,
    )
    (prefix / "lib").mkdir(parents=True, exist_ok=True)
    shutil.copy2(build / "x64" / "Release" / "vpxmd.lib", prefix / "lib" / "vpx.lib")
    shutil.copytree(source / "vpx", prefix / "include" / "vpx", dirs_exist_ok=True)
    licenses = Path(os.environ["PREFIX"]) / "licenses" / "libvpx"
    licenses.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source / "LICENSE", licenses / "LICENSE")
    shutil.copy2(source / "PATENTS", licenses / "PATENTS")
    shutil.copy2(source / "third_party" / "x86inc" / "LICENSE", licenses / "x86inc-LICENSE")


if __name__ == "__main__":
    main()
