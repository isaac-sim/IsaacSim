# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Build the pinned native WebRTC transport with packaged SRTP and bundled ICE/SCTP dependencies."""

import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from source.libraries.build_resources import resolve_jobs  # noqa: E402

prefix = Path(os.environ["PREFIX"])
if os.name == "nt":
    # GPU test workers may have only the repository's packaged MSVC toolchain.
    from source.libraries.tools.build import ensure_windows_msvc_environment

    ensure_windows_msvc_environment()
    prefix /= "Library"
subprocess.run(
    [
        "cmake",
        "-S",
        ".",
        "-B",
        "build",
        "-G",
        "Ninja",
        f"-DCMAKE_INSTALL_PREFIX={prefix}",
        f"-DCMAKE_PREFIX_PATH={prefix}",
        "-DCMAKE_BUILD_TYPE=Release",
        "-DCMAKE_INSTALL_LIBDIR=lib",
        "-DBUILD_SHARED_LIBS=ON",
        "-DBUILD_SHARED_DEPS_LIBS=OFF",
        "-DUSE_SYSTEM_SRTP=ON",
        "-DUSE_SYSTEM_PLOG=ON",
        "-DUSE_SYSTEM_JSON=ON",
        "-DNO_EXAMPLES=ON",
        "-DNO_TESTS=ON",
        "-DNO_WEBSOCKET=OFF",
        "-DCMAKE_POLICY_VERSION_MINIMUM=3.5",
        "-DENABLE_WARNINGS_AS_ERRORS=OFF",
        "-Dsctp_build_programs=OFF",
        "-Dsctp_build_tests=OFF",
    ],
    check=True,
)
# Optional CI limits are explicitly forwarded through the isolated recipe environment.
for variable in ("IPP_RUNNER_CPU_REQUEST", "IPP_RUNNER_CPU_LIMIT", "OMNI_REPO_BUILD_JOBS"):
    if os.environ.get(variable) == "":
        del os.environ[variable]
backend_jobs = os.environ.get("CPU_COUNT")
build_jobs = resolve_jobs(int(backend_jobs) if backend_jobs is not None else None)
print(f"libdatachannel: building with {build_jobs} workers", flush=True)
subprocess.run(["cmake", "--build", "build", "--parallel", str(build_jobs)], check=True)
subprocess.run(["cmake", "--install", "build"], check=True)
