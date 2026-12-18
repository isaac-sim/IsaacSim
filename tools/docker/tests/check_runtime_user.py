# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check UID setup against the packaged Python in a built container image."""

from __future__ import annotations

import grp
import json
import os
import pwd
import tempfile
from pathlib import Path


def main() -> None:
    """Require the requested non-root identity, writable state, and no extra privilege."""
    uid, gid = int(os.environ["LOCAL_UID"]), int(os.environ["LOCAL_GID"])
    if uid <= 0 or gid <= 0 or (os.getuid(), os.getgid()) != (uid, gid):
        raise RuntimeError("The command did not run under the requested non-root UID/GID")
    user = pwd.getpwuid(uid).pw_name
    if os.environ.get("HOME") != "/isaac-sim" or any(os.environ.get(key) != user for key in ("USER", "LOGNAME")):
        raise RuntimeError("Runtime home or account environment is inconsistent")
    groups = os.getgroups()
    if 0 in groups or grp.getgrnam("isaac-sim").gr_gid not in groups:
        raise RuntimeError("Runtime supplementary groups do not preserve the installation group safely")
    status = dict(line.split(":", 1) for line in Path("/proc/self/status").read_text().splitlines() if ":" in line)
    if int(status["CapEff"].strip(), 16) or status["NoNewPrivs"].strip() != "1":
        raise RuntimeError("Runtime capabilities or no-new-privileges state is incorrect")
    installation = Path("/isaac-sim/kit/python/bin/python3").stat()
    if installation.st_uid != 0 or installation.st_mode & 0o022:
        raise RuntimeError("The installation must remain root-owned and not group/world writable")
    for directory in (
        "/isaac-sim/.cache",
        "/isaac-sim/.config",
        "/isaac-sim/.ros",
        "/isaac-sim/.nv/ComputeCache",
        "/isaac-sim/kit/cache",
        "/isaac-sim/.nvidia-omniverse",
        "/isaac-sim/.nvidia-omniverse/config",
        "/isaac-sim/.nvidia-omniverse/logs",
        "/isaac-sim/.local/share/ov/data",
        "/isaac-sim/.local/share/ov/pkg",
        "/isaac-sim/Documents",
        "/var/cache/hub",
    ):
        with tempfile.NamedTemporaryFile(mode="w", prefix="uid-smoke-", dir=directory) as output:
            output.write("Runtime state is writable.\n")
            output.flush()
            metadata = Path(output.name).stat()
            if (metadata.st_uid, metadata.st_gid) != (uid, gid):
                raise RuntimeError(f"Unexpected ownership for new runtime state in {directory}")
    print(json.dumps({"uid": uid, "gid": gid, "user": user, "groups": groups, "runtime_state": "writable"}))


if __name__ == "__main__":
    main()
