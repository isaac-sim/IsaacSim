# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Build the shared OpenSSL provider with the repository's Windows toolchain."""

import os
import shutil
import subprocess
import sys
from pathlib import Path

recipe = Path(__file__).resolve().parent
sys.path.insert(0, str(recipe.parents[2]))
from source.libraries.tools.build import ensure_windows_msvc_environment  # noqa: E402

ensure_windows_msvc_environment()
prefix = Path(os.environ["PREFIX"]) / "Library"
# Keep the fallback configuration outside any user-writable package directory.
config_path = Path(os.environ["CommonProgramFiles"]) / "ssl"
subprocess.run(
    [
        "perl",
        "Configure",
        "VC-WIN64A",
        f"--prefix={prefix}",
        f"--openssldir={config_path}",
        "--libdir=lib",
        "shared",
        "threads",
        "enable-legacy",
        "no-fips",
        "no-module",
        "no-zlib",
    ],
    check=True,
)
subprocess.run(["nmake", "/nologo", "/s"], check=True)
test_env = {
    **os.environ,
    "TESTS": "test_sslapi test_quicapi test_sslextension test_ssl_new test_dtls test_x509",
    "HARNESS_JOBS": "4",
}
subprocess.run(["nmake", "/nologo", "/s", "test"], check=True, env=test_env)
subprocess.run(["nmake", "/nologo", "/s", "install_sw"], check=True)

pkg_config = prefix / "lib/pkgconfig"
pkg_config.mkdir(parents=True, exist_ok=True)
for metadata in recipe.glob("*.pc"):
    shutil.copyfile(metadata, pkg_config / metadata.name)
