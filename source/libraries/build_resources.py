# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Bound build workers by the CPU allocation visible to the current process."""

from __future__ import annotations

import os
import re
import sys
from decimal import Decimal
from pathlib import Path, PurePosixPath

__all__ = ["available_cpu_count", "resolve_jobs"]

_CPU_ENVIRONMENT_VARIABLES = ("IPP_RUNNER_CPU_REQUEST", "IPP_RUNNER_CPU_LIMIT", "OMNI_REPO_BUILD_JOBS")
_CGROUP_MEMBERSHIP_FILE = Path("/proc/self/cgroup")
_CGROUP_MOUNTINFO_FILE = Path("/proc/self/mountinfo")
_CPU_QUANTITY_PATTERN = re.compile(r"(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)m?")


def _parse_cpu_quantity(name: str, value: str) -> int:
    """Convert a positive CPU allocation to whole workers, allowing one fractional worker.

    Args:
        name: Name of the setting, used in error messages.
        value: CPU quantity in cores or millicores.

    Returns:
        Number of whole workers.

    Raises:
        ValueError: The value is not a positive CPU core or millicore quantity.
    """
    quantity = value.strip()
    if _CPU_QUANTITY_PATTERN.fullmatch(quantity) is None:
        raise ValueError(f"{name} must specify positive CPU cores or millicores, got {value!r}")
    cores = Decimal(quantity[:-1]) / 1000 if quantity.endswith("m") else Decimal(quantity)
    if cores <= 0:
        raise ValueError(f"{name} must specify positive CPU cores or millicores, got {value!r}")
    return max(1, int(cores))


def _read_text(path: Path) -> str | None:
    """Read an optional kernel interface, ignoring unavailable or unsupported files."""
    try:
        return path.read_text(encoding="utf-8")
    except (OSError, UnicodeError):
        return None


def _decode_mount_path(value: str) -> str:
    """Decode the octal escapes used by Linux mountinfo path fields."""
    return re.sub(r"\\([0-7]{3})", lambda match: chr(int(match.group(1), 8)), value)


def _read_quota(directory: Path, version: int) -> int | None:
    """Read the whole-worker quota at one visible cgroup directory."""
    if version == 2:
        fields = (_read_text(directory / "cpu.max") or "").split()
    else:
        fields = [
            _read_text(directory / "cpu.cfs_quota_us"),
            _read_text(directory / "cpu.cfs_period_us"),
        ]
    if len(fields) != 2 or fields[0] in (None, "max") or fields[1] is None:
        return None
    try:
        quota, period = (int(value) for value in fields)
    except ValueError:
        return None
    if quota <= 0 or period <= 0:
        return None
    return max(1, quota // period)


def _read_cgroup_cpu_limits() -> list[int]:
    """Read current and visible ancestor quotas from Linux cgroup v1 and v2 mounts."""
    if sys.platform != "linux":
        return []
    memberships = _read_text(_CGROUP_MEMBERSHIP_FILE)
    mounts = _read_text(_CGROUP_MOUNTINFO_FILE)
    if memberships is None or mounts is None:
        return []
    paths: dict[int, PurePosixPath] = {}
    for line in memberships.splitlines():
        fields = line.split(":", 2)
        if len(fields) != 3:
            continue
        version = 2 if fields[0] == "0" and not fields[1] else 1 if "cpu" in fields[1].split(",") else None
        path = PurePosixPath(fields[2])
        if version is not None and path.is_absolute() and ".." not in path.parts:
            paths[version] = path

    limits = []
    for line in mounts.splitlines():
        before, separator, after = line.partition(" - ")
        fields, filesystem = before.split(), after.split()
        if not separator or len(fields) < 6 or len(filesystem) < 3:
            continue
        version = 2 if filesystem[0] == "cgroup2" else 1 if filesystem[0] == "cgroup" else None
        if version not in paths or (version == 1 and "cpu" not in filesystem[2].split(",")):
            continue
        mount_root = PurePosixPath(_decode_mount_path(fields[3]))
        if not mount_root.is_absolute() or ".." in mount_root.parts:
            continue
        try:
            relative = paths[version].relative_to(mount_root)
        except ValueError:
            continue
        mount_point = Path(_decode_mount_path(fields[4]))
        if not mount_point.is_absolute():
            continue
        directory = mount_point.joinpath(*relative.parts)
        while True:
            quota = _read_quota(directory, version)
            if quota is not None:
                limits.append(quota)
            if directory == mount_point:
                break
            directory = directory.parent
    return limits


def available_cpu_count() -> int:
    """Return the smallest visible hardware, affinity, CI, or cgroup CPU allocation.

    Fractional allocations are rounded down, with at least one worker. CI quantities
    accept cores or millicores. Unavailable kernel interfaces are ignored.

    Returns:
        Positive worker budget for this process.

    Raises:
        ValueError: If a present CI allocation is not a positive CPU quantity.

    Example:

        .. code-block:: python

            print(available_cpu_count())
    """
    limits = []
    host_count = os.cpu_count()
    if host_count is not None and host_count > 0:
        limits.append(host_count)
    affinity = getattr(os, "sched_getaffinity", None)
    if affinity is not None:
        try:
            count = len(affinity(0))
            if count:
                limits.append(count)
        except (OSError, NotImplementedError):
            pass
    for name in _CPU_ENVIRONMENT_VARIABLES:
        if name in os.environ:
            limits.append(_parse_cpu_quantity(name, os.environ[name]))
    limits.extend(_read_cgroup_cpu_limits())
    return min(limits, default=1)


def resolve_jobs(requested: int | None = None, *, default_limit: int | None = None) -> int:
    """Cap a requested worker count or default by the current CPU allocation.

    Args:
        requested: Explicit positive worker limit, or None to choose a default.
        default_limit: Optional limit applied only when no explicit count is supplied.

    Returns:
        Positive worker count no larger than the available CPU allocation.

    Raises:
        ValueError: If a worker limit or CI CPU quantity is invalid.

    Example:

        .. code-block:: python

            print(resolve_jobs(default_limit=4))
    """
    for name, value in (("requested", requested), ("default_limit", default_limit)):
        if value is not None and (isinstance(value, bool) or not isinstance(value, int) or value < 1):
            raise ValueError(f"{name} must be a positive integer")
    limit = requested if requested is not None else default_limit
    available = available_cpu_count()
    return min(available, limit) if limit is not None else available
