# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Download, verify, and stage the codeless schema package of the pinned OVRTX runtime."""

from __future__ import annotations

import argparse
import hashlib
import os
import tempfile
import urllib.error
import urllib.request
import uuid
from pathlib import Path, PurePosixPath
from zipfile import ZipFile

VERSION = "0.7.0.1794596436"
SHA256 = "b5e5fad18758c862d6628ee6812bf3f194fefc9f62e8d0a565ccbef8b6267d32"
URL = "https://github.com/NVIDIA-Omniverse/ovrtx/releases/download/v0.7.0/ovrtx-schemas%400.7.0.1794596436.zip"
REPOSITORY_ROOT = Path(__file__).resolve().parents[1]


def verify_archive(data: bytes) -> None:
    """Reject archive content that does not match the pinned release.

    Args:
        data: Archive bytes.

    Raises:
        ValueError: The archive checksum does not match the pinned release.
    """
    if hashlib.sha256(data).hexdigest() != SHA256:
        raise ValueError(f"Schema archive SHA-256 does not match OVRTX {VERSION}")


def download_archive(cache: Path, *, offline: bool = False) -> Path:
    """Download the package once, verifying it before publishing it to the cache.

    Args:
        cache: Cache path of the archive.
        offline: Whether downloading is forbidden.

    Returns:
        Path of the cached archive.

    Raises:
        FileNotFoundError: The archive is not cached and offline mode is requested.
        urllib.error.HTTPError: Downloading fails, including after one retry for HTTP 618.
        ValueError: The cached or downloaded archive does not match the pinned checksum.
    """
    if cache.is_file():
        verify_archive(cache.read_bytes())
        return cache
    if offline:
        raise FileNotFoundError(
            f"OVRTX schema archive is not cached at {cache}. Supply --archive or ISAACSIM_OVRTX_SCHEMA_ARCHIVE, "
            "or run the library build without --no-pull."
        )
    try:
        response = urllib.request.urlopen(URL, timeout=120)
    except urllib.error.HTTPError as error:
        if error.code != 618:
            raise
        error.close()
        # A cached GitHub redirect can contain an expired release-asset JWT.
        # Fetch a fresh redirect once; archive verification still pins the content.
        request = urllib.request.Request(f"{URL}?cache_bust={uuid.uuid4().hex}", headers={"Cache-Control": "no-cache"})
        response = urllib.request.urlopen(request, timeout=120)
    with response:
        data = response.read()
    verify_archive(data)
    cache.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=cache.parent, delete=False) as stream:
        temporary = Path(stream.name)
        stream.write(data)
    try:
        temporary.replace(cache)
    finally:
        temporary.unlink(missing_ok=True)
    return cache


def stage_schemas(archive: Path, destination: Path) -> None:
    """Stage verified schema resources and their supplier license.

    Args:
        archive: Verified archive path.
        destination: Directory receiving the schema resources.

    Raises:
        ValueError: A resource path is invalid or the archive has no root ``plugInfo.json``.
    """
    verify_archive(archive.read_bytes())
    license_name = f"ovrtx-schemas-{VERSION}-LICENSE.txt"
    with ZipFile(archive) as source:
        resources = {}
        for entry in source.infolist():
            path = PurePosixPath(entry.filename)
            if entry.is_dir() or path.parts[0] != "ovrtx-schemas":
                continue
            if path == PurePosixPath("ovrtx-schemas/LICENSE"):
                resources[license_name] = source.read(entry)
                continue
            if path.name not in ("plugInfo.json", "generatedSchema.usda"):
                continue
            if ".." in path.parts or "\\" in entry.filename:
                raise ValueError(f"Invalid schema resource path: {entry.filename}")
            resources[str(path.relative_to("ovrtx-schemas"))] = source.read(entry)
    if "plugInfo.json" not in resources:
        raise ValueError("Schema archive is missing its root plugInfo.json")
    for name, data in resources.items():
        output = destination / name
        if output.is_file() and output.read_bytes() == data:
            continue
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_bytes(data)
    for staged_license in destination.glob("ovrtx-schemas-*-LICENSE.txt"):
        if staged_license.name not in resources:
            staged_license.unlink(missing_ok=True)


def main() -> None:
    """Fetch the released package, or use a supplied copy, and stage it for CMake."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, default=os.environ.get("ISAACSIM_OVRTX_SCHEMA_ARCHIVE"))
    parser.add_argument(
        "--offline", action="store_true", help="Use an explicit archive or verified cache without downloading."
    )
    target_deps = Path(
        os.environ.get("ISAACSIM_TARGET_DEPS_DIR", REPOSITORY_ROOT / "_build" / "isaacsim-libraries-target-deps")
    )
    parser.add_argument("--destination", type=Path, default=target_deps / "ovrtx_schemas")
    args = parser.parse_args()
    archive = args.archive or download_archive(
        REPOSITORY_ROOT / "_build" / "cache" / "schema-archives" / f"ovrtx-schemas@{VERSION}.zip", offline=args.offline
    )
    stage_schemas(archive, args.destination)


if __name__ == "__main__":
    main()
