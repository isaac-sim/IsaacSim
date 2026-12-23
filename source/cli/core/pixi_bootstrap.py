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

"""Download and verify the pinned Pixi executable.

The source launcher and the examples runner share this module, so it uses only the standard library.
"""

from __future__ import annotations

import contextlib
import hashlib
import json
import os
import platform
import re
import stat
import sys
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path
from typing import Any, BinaryIO

BOOTSTRAP_METADATA = "pixi-bootstrap.json"
CACHE_DIRECTORY = Path("_build") / "cache" / "pixi"
DOWNLOAD_TIMEOUT_SECONDS = 120
LOCK_TIMEOUT_SECONDS = 120
WINDOWS_CUDA_DRIVER_BLOCKER = (
    b"Intentionally invalid DLL: prevent CPU-only Pixi builds from loading the system CUDA driver.\n"
)
SHA256_PATTERN = re.compile(r"[0-9a-f]{64}")
VERSION_PATTERN = re.compile(r"[0-9]+\.[0-9]+\.[0-9]+")
APPROVED_REDIRECT_HOSTS = frozenset(
    {
        "github.com",
        "objects.githubusercontent.com",
        "release-assets.githubusercontent.com",
    }
)


class PixiBootstrapError(RuntimeError):
    """Error raised when the pinned Pixi executable cannot be used safely."""


@dataclass(frozen=True)
class PixiRelease:
    """Pinned Pixi release artifact for one host.

    Args:
        version: Exact Pixi release version.
        platform_name: Repository platform identifier.
        url: Official release artifact URL.
        sha256: Expected artifact digest.
    """

    version: str
    platform_name: str
    url: str
    sha256: str


class _OfficialRedirectHandler(urllib.request.HTTPRedirectHandler):
    """URL redirect handler restricted to official GitHub release hosts."""

    def redirect_request(
        self,
        request: urllib.request.Request,
        file_pointer: Any,
        code: int,
        message: str,
        headers: Any,
        new_url: str,
    ) -> urllib.request.Request | None:
        """Validate a redirect before following it."""
        _validate_download_url(new_url, allow_release_asset_host=True)
        return super().redirect_request(request, file_pointer, code, message, headers, new_url)


def _detect_platform() -> str:
    """Return the supported platform identifier for the current host.

    Returns:
        Platform identifier such as ``linux-x86_64``.

    Raises:
        PixiBootstrapError: If the host operating system or architecture is unsupported.
    """
    machine = platform.machine().lower()
    if sys.platform == "win32" and machine in {"amd64", "x86_64"}:
        return "windows-x86_64"
    if sys.platform.startswith("linux") and machine in {"amd64", "x86_64"}:
        return "linux-x86_64"
    if sys.platform.startswith("linux") and machine in {"aarch64", "arm64"}:
        return "linux-aarch64"
    raise PixiBootstrapError(f"Unsupported Pixi host: {sys.platform}/{machine}")


def _read_nonempty_string(table: dict[str, Any], key: str, context: str) -> str:
    """Read a required nonempty string from bootstrap metadata.

    Args:
        table: Metadata table.
        key: Key to read.
        context: Name of the table used in error messages.

    Returns:
        The string value.

    Raises:
        PixiBootstrapError: The key is missing or is not a nonempty string.
    """
    value = table.get(key)
    if not isinstance(value, str) or not value:
        raise PixiBootstrapError(f"{context}.{key} must be a nonempty string")
    return value


def _validate_download_url(url: str, *, allow_release_asset_host: bool = False) -> None:
    """Validate an official Pixi artifact or redirect URL.

    Args:
        url: URL to validate.
        allow_release_asset_host: Whether the approved release asset hosts are accepted.

    Raises:
        PixiBootstrapError: The URL is not an approved official HTTPS URL.
    """
    parsed = urllib.parse.urlparse(url)
    allowed_hosts = APPROVED_REDIRECT_HOSTS if allow_release_asset_host else frozenset({"github.com"})
    if parsed.scheme != "https" or parsed.hostname not in allowed_hosts or parsed.username or parsed.password:
        raise PixiBootstrapError(f"Pixi download URL is not an approved official HTTPS URL: {url}")


def _load_release(metadata_path: Path, platform_name: str) -> PixiRelease:
    """Load and validate the pinned release for one platform.

    Args:
        metadata_path: Path of the bootstrap metadata.
        platform_name: Platform to select.

    Returns:
        The pinned release for the platform.

    Raises:
        PixiBootstrapError: The metadata cannot be read or is malformed, or does not provide an official artifact for
            the platform.
    """
    try:
        document = json.loads(metadata_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise PixiBootstrapError(f"Cannot read Pixi bootstrap metadata {metadata_path}: {error}") from error
    if not isinstance(document, dict) or set(document) != {"version", "platforms"}:
        raise PixiBootstrapError(f"Pixi bootstrap metadata has invalid top-level fields: {metadata_path}")
    version = _read_nonempty_string(document, "version", str(metadata_path))
    if VERSION_PATTERN.fullmatch(version) is None:
        raise PixiBootstrapError(f"Pixi bootstrap version must be exact: {version}")
    platforms = document["platforms"]
    if not isinstance(platforms, dict) or platform_name not in platforms:
        raise PixiBootstrapError(f"Pixi {version} has no bootstrap artifact for {platform_name}")
    artifact = platforms[platform_name]
    if not isinstance(artifact, dict) or set(artifact) != {"url", "sha256"}:
        raise PixiBootstrapError(f"Pixi bootstrap artifact has invalid fields for {platform_name}")
    url = _read_nonempty_string(artifact, "url", platform_name)
    sha256 = _read_nonempty_string(artifact, "sha256", platform_name)
    _validate_download_url(url)
    expected_prefix = f"https://github.com/prefix-dev/pixi/releases/download/v{version}/pixi-"
    if not url.startswith(expected_prefix) or "/latest/" in url:
        raise PixiBootstrapError(f"Pixi artifact URL does not name the pinned official release: {url}")
    if SHA256_PATTERN.fullmatch(sha256) is None:
        raise PixiBootstrapError(f"Pixi artifact SHA-256 is invalid for {platform_name}")
    return PixiRelease(version, platform_name, url, sha256)


def _compute_sha256(path: Path) -> str:
    """Compute the SHA-256 digest of a file.

    Args:
        path: File to hash.

    Returns:
        Hexadecimal SHA-256 digest.

    Raises:
        PixiBootstrapError: The executable cannot be read.
    """
    digest = hashlib.sha256()
    try:
        with path.open("rb") as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(chunk)
    except OSError as error:
        raise PixiBootstrapError(f"Cannot hash Pixi executable {path}: {error}") from error
    return digest.hexdigest()


def _ensure_safe_directory(path: Path, build_root: Path) -> None:
    """Create cache directories below the selected build root without nested symbolic links.

    Args:
        path: Directory to create.
        build_root: Build directory the path must stay within.

    Raises:
        PixiBootstrapError: The path is outside the build directory or is not a real directory.
    """
    try:
        relative_parts = path.relative_to(build_root).parts
    except ValueError as error:
        raise PixiBootstrapError(f"Pixi cache must remain inside the build directory: {path}") from error
    current = build_root
    for part in relative_parts:
        current = current / part
        try:
            info = current.lstat()
        except FileNotFoundError:
            try:
                current.mkdir(mode=0o700)
            except FileExistsError:
                pass
            info = current.lstat()
        if stat.S_ISLNK(info.st_mode) or not stat.S_ISDIR(info.st_mode):
            raise PixiBootstrapError(f"Pixi cache path is not a real directory: {current}")


@contextlib.contextmanager
def _exclusive_lock(path: Path) -> Iterator[None]:
    """Acquire an exclusive cross-process bootstrap lock.

    Args:
        path: Lock file path.

    Yields:
        Control while the lock is held.

    Raises:
        PixiBootstrapError: The lock is not acquired before the timeout.
    """
    deadline = time.monotonic() + LOCK_TIMEOUT_SECONDS
    descriptor = os.open(path, os.O_CREAT | os.O_RDWR, 0o600)
    try:
        while True:
            try:
                if os.name == "nt":
                    import msvcrt

                    os.lseek(descriptor, 0, os.SEEK_SET)
                    if os.fstat(descriptor).st_size == 0:
                        os.write(descriptor, b"0")
                    os.lseek(descriptor, 0, os.SEEK_SET)
                    msvcrt.locking(descriptor, msvcrt.LK_NBLCK, 1)
                else:
                    import fcntl

                    fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except (BlockingIOError, OSError):
                if time.monotonic() >= deadline:
                    raise PixiBootstrapError(f"Timed out waiting for Pixi bootstrap lock: {path}") from None
                time.sleep(0.1)
        yield
    finally:
        if os.name == "nt":
            import msvcrt

            os.lseek(descriptor, 0, os.SEEK_SET)
            with contextlib.suppress(OSError):
                msvcrt.locking(descriptor, msvcrt.LK_UNLCK, 1)
        else:
            import fcntl

            with contextlib.suppress(OSError):
                fcntl.flock(descriptor, fcntl.LOCK_UN)
        os.close(descriptor)


def _download_release(release: PixiRelease, output: BinaryIO) -> None:
    """Download one official Pixi release artifact into an exclusive file.

    Args:
        release: Pinned release to download.
        output: Destination file.

    Raises:
        PixiBootstrapError: The release cannot be downloaded or written.
    """
    opener = urllib.request.build_opener(_OfficialRedirectHandler())
    request = urllib.request.Request(release.url, headers={"User-Agent": "isaac-sim-pixi-bootstrap/1"})
    try:
        with opener.open(request, timeout=DOWNLOAD_TIMEOUT_SECONDS) as response:
            _validate_download_url(response.geturl(), allow_release_asset_host=True)
            while chunk := response.read(1024 * 1024):
                output.write(chunk)
            output.flush()
            os.fsync(output.fileno())
    except (OSError, urllib.error.URLError) as error:
        raise PixiBootstrapError(
            f"Cannot download official Pixi {release.version} from {release.url}: {error}"
        ) from error


def _install_windows_cuda_driver_blocker(cache_root: Path) -> None:
    """Block Rattler's optional CUDA probe from loading a broken system driver.

    Args:
        cache_root: Pixi cache root.

    Raises:
        PixiBootstrapError: An unverified CUDA driver blocker already exists.
    """
    blocker = cache_root / "nvcuda.dll"
    if blocker.is_file() and not blocker.is_symlink():
        if blocker.read_bytes() != WINDOWS_CUDA_DRIVER_BLOCKER:
            raise PixiBootstrapError(f"Unverified CUDA driver blocker exists at {blocker}")
        return
    if blocker.exists() or blocker.is_symlink():
        raise PixiBootstrapError(f"Unverified CUDA driver blocker exists at {blocker}")
    descriptor, temporary_name = tempfile.mkstemp(prefix="nvcuda-blocker-", dir=cache_root)
    temporary = Path(temporary_name)
    try:
        with os.fdopen(descriptor, "wb") as output:
            output.write(WINDOWS_CUDA_DRIVER_BLOCKER)
            output.flush()
            os.fsync(output.fileno())
        os.replace(temporary, blocker)
    except Exception:
        with contextlib.suppress(OSError):
            temporary.unlink()
        raise


def ensure_pixi(
    *,
    repository_root: Path,
    platform_name: str | None = None,
    metadata_path: Path | None = None,
) -> Path:
    """Return a verified repository-pinned Pixi executable.

    Args:
        repository_root: Directory that owns the ``_build/cache/pixi`` download cache.
        platform_name: Host platform override used by tests.
        metadata_path: Bootstrap metadata override used by tests.

    Returns:
        Path to the verified executable.

    Raises:
        PixiBootstrapError: If metadata, cache safety, download, or verification fails.
    """
    root = repository_root.resolve()
    selected_platform = platform_name or _detect_platform()
    selected_metadata = metadata_path or Path(__file__).with_name(BOOTSTRAP_METADATA)
    release = _load_release(selected_metadata, selected_platform)
    build_root = root / "_build"
    try:
        build_root.mkdir(exist_ok=True)
    except OSError as error:
        raise PixiBootstrapError(f"Cannot create build output directory {build_root}: {error}") from error
    cache_root = root / CACHE_DIRECTORY / release.version / selected_platform
    _ensure_safe_directory(cache_root, build_root)
    executable = cache_root / ("pixi.exe" if selected_platform.startswith("windows-") else "pixi")
    lock_path = cache_root / "bootstrap.lock"
    with _exclusive_lock(lock_path):
        if executable.is_file() and not executable.is_symlink() and _compute_sha256(executable) == release.sha256:
            if os.name != "nt" and not os.access(executable, os.X_OK):
                executable.chmod(0o700)
            if selected_platform.startswith("windows-"):
                _install_windows_cuda_driver_blocker(cache_root)
            return executable
        if executable.exists() or executable.is_symlink():
            raise PixiBootstrapError(
                f"Unverified Pixi cache entry exists at {executable}. Remove it before bootstrapping again."
            )
        descriptor, temporary_name = tempfile.mkstemp(prefix="pixi-download-", dir=cache_root)
        temporary = Path(temporary_name)
        try:
            with os.fdopen(descriptor, "wb") as output:
                _download_release(release, output)
            actual_digest = _compute_sha256(temporary)
            if actual_digest != release.sha256:
                raise PixiBootstrapError(
                    f"Pixi {release.version} digest mismatch for {release.platform_name}: "
                    f"expected {release.sha256}, received {actual_digest}"
                )
            temporary.chmod(0o700)
            os.replace(temporary, executable)
        except Exception:
            with contextlib.suppress(OSError):
                temporary.unlink()
            raise
        if selected_platform.startswith("windows-"):
            _install_windows_cuda_driver_blocker(cache_root)
    return executable
