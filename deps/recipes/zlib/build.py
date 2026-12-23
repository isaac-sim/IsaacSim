# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Build the pinned Windows zlib provider using the repository's toolchain."""

import os
import shutil
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from source.libraries.build_resources import resolve_jobs  # noqa: E402
from source.libraries.tools.build import ensure_windows_msvc_environment  # noqa: E402

prefix = Path(os.environ["PREFIX"])
library = prefix / "Library"
compiler = ensure_windows_msvc_environment()
if compiler is None:
    raise RuntimeError("The Windows zlib recipe requires MSVC")

# Keep nested CMake test builds out of Pixi's deep source tree so MSVC can open their manifests.
with TemporaryDirectory(prefix="zlib-") as build_dir:
    subprocess.run(
        [
            "cmake",
            "-S",
            ".",
            "-B",
            build_dir,
            "-G",
            "Ninja",
            f"-DCMAKE_C_COMPILER={compiler}",
            "-DCMAKE_BUILD_TYPE=Release",
            f"-DCMAKE_INSTALL_PREFIX={library}",
            "-DCMAKE_INSTALL_LIBDIR=lib",
            "-DZLIB_BUILD_TESTING=ON",
        ],
        check=True,
    )
    for variable in ("IPP_RUNNER_CPU_REQUEST", "IPP_RUNNER_CPU_LIMIT", "OMNI_REPO_BUILD_JOBS"):
        if os.environ.get(variable) == "":
            del os.environ[variable]
    backend_jobs = os.environ.get("CPU_COUNT")
    jobs = resolve_jobs(int(backend_jobs) if backend_jobs is not None else None)
    subprocess.run(["cmake", "--build", build_dir, "--parallel", str(jobs)], check=True)
    subprocess.run(["ctest", "--test-dir", build_dir, "--output-on-failure"], check=True)
    subprocess.run(["cmake", "--install", build_dir], check=True)

shutil.copyfile(library / "bin/zlib.dll", prefix / "zlib.dll")
for name in ("z.lib", "zdll.lib"):
    shutil.copyfile(library / "lib/zlib.lib", library / "lib" / name)
