# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Restore license text in the pip notices copied into Isaac Sim packages."""

from __future__ import annotations

import argparse
import hashlib
import os
import re
import stat
import sys
import tempfile
from collections.abc import Iterable
from pathlib import Path
from zipfile import BadZipFile, ZipFile

_PACKAGE = rb"[a-zA-Z0-9][a-zA-Z0-9_.-]*"
_VERSION = rb"[0-9][a-zA-Z0-9_.+!]*"
_HEADING = re.compile(rb"(?m)^(" + _PACKAGE + rb"-" + _VERSION + rb")\r?\n(-+)\r?\n")
_ERROR_CODE = re.compile(rb"<Code>\s*(?:AccessDenied|NoSuchBucket|NoSuchKey)\s*</Code>", re.IGNORECASE)
_ERROR_DOCUMENT = re.compile(rb"(?:<\?xml[^?]*\?>\s*)?<Error>.*?</Error>", re.IGNORECASE | re.DOTALL)
_AGGREGATE = "PACKAGE-LICENSES/PIP-packages-LICENSES.txt"
_COMPATIBILITY_CHECK = "isaacsim.app.compatibility_check"
_EXTENSION_NOTICE = "PACKAGE-LICENSES/dependencies/PIP-packages-LICENSES.txt"
_PACKAGE_NOTICES = (
    _AGGREGATE,
    f"exts/isaacsim.app.about/{_EXTENSION_NOTICE}",
    f"exts/isaacsim.app.setup/{_EXTENSION_NOTICE}",
    # publish_exts --from-package consumes this copy for the registry package.
    f"extsInternal/{_COMPATIBILITY_CHECK}/{_EXTENSION_NOTICE}",
)
_WHEEL_KIT_TARGETS = {"manylinux_2_35_x86_64": "lx64", "win_amd64": "wx64", "manylinux_2_35_aarch64": "la64"}
_COMPATIBILITY_REGISTRY_BUILD = f"{_COMPATIBILITY_CHECK}-1.1.9+110.4.2"

# cuMotion and cuSPARSELt supply their own agreements.
_PACKAGED_LICENSES = {
    "cumotion-1.1.0a2": "_build/target-deps/cumotion/PACKAGE-LICENSES/cumotion-LICENSE.md",
    "nvidia-cusparselt-cu12-0.7.1": "_build/target-deps/isaac_nv_prebundle/nvidia/cusparselt/LICENSE.txt",
}


class NoticeRepairError(RuntimeError):
    """A malformed section requires verified license text for its package version."""


def _package_key(name: str, version: str) -> str:
    """Return the normalized package name paired with its exact version.

    Args:
        name: Package name from a notice heading or license record.
        version: Package version from the same heading or record.

    Returns:
        The key used to identify a matching license.
    """
    return f"{re.sub(r'[-_.]+', '-', name.lower())}-{version}"


def _is_error_document(content: bytes) -> bool:
    """Check whether the content consists of a single XML error document.

    Args:
        content: Bytes from a notice or package section.

    Returns:
        Whether the error document accounts for the entire non-whitespace body.
    """
    stripped = content.strip()
    match = _ERROR_DOCUMENT.match(stripped)
    return match is not None and match.end() == len(stripped)


def _license_text(root: Path, heading: str) -> bytes:
    """Read verified license text for an exact package and version.

    Args:
        root: Isaac Sim checkout containing license records and build inputs.
        heading: Package and version from the generated notice.

    Returns:
        The license body without the tracked record header or surrounding newlines.

    Raises:
        NoticeRepairError: If the replacement is missing, mismatched, or invalid.
    """
    name, version = heading.rsplit("-", 1)
    key = _package_key(name, version)
    packaged_license = _PACKAGED_LICENSES.get(key)
    path = root / (packaged_license or f"licenses/{key}.txt")
    if not path.is_file():
        raise NoticeRepairError(f"Missing verified license text for {heading}: {path}")

    text = path.read_bytes()
    if packaged_license is None:
        metadata, separator, text = text.partition(b"\n\n")
        lines = metadata.decode("utf-8").splitlines()
        if (
            not separator
            or len(lines) < 2
            or not lines[0].startswith("Package: ")
            or not lines[1].startswith("Version: ")
            or _package_key(lines[0].removeprefix("Package: "), lines[1].removeprefix("Version: ")) != key
        ):
            raise NoticeRepairError(f"Tracked license identity does not match {heading}: {path}")

    if not text.strip() or _ERROR_CODE.search(text) or _is_error_document(text):
        raise NoticeRepairError(f"Verified license text for {heading} is invalid: {path}")
    return text.strip(b"\r\n")


def _repair_notice(root: Path, notice: Path, content: bytes) -> bytes:
    """Replace isolated error documents while preserving the valid sections.

    Args:
        root: Isaac Sim checkout containing the replacement license text.
        notice: Path used to identify the malformed notice in diagnostics.
        content: Original notice bytes.

    Returns:
        Notice bytes with each invalid section restored.

    Raises:
        NoticeRepairError: If an error cannot be isolated or replaced.
    """
    headings = [match for match in _HEADING.finditer(content) if len(match[1]) == len(match[2])]
    result = []
    offset = 0
    for index, match in enumerate(headings):
        end = headings[index + 1].start() if index + 1 < len(headings) else len(content)
        body = content[match.end() : end]
        if not _ERROR_CODE.search(body):
            continue
        heading = match[1].decode("ascii")
        if not _is_error_document(body):
            raise NoticeRepairError(f"Cannot isolate the error document for {heading} in {notice}")

        result.append(content[offset : match.end()])
        restored = _license_text(root, heading).replace(b"\r\n", b"\n")
        newline = b"\r\n" if match[0].endswith(b"\r\n") else b"\n"
        result.extend((restored.replace(b"\n", newline), newline * 2))
        offset = end

    result.append(content[offset:])
    repaired = b"".join(result)
    if _ERROR_CODE.search(repaired):
        raise NoticeRepairError(f"Unrecognized object-store error in {notice}")
    return repaired


def repair_pip_notices(root: Path) -> None:
    """Restore malformed sections in the build's aggregate and target pip notices.

    Args:
        root: Isaac Sim checkout containing the generated notices and license inputs.

    Raises:
        NoticeRepairError: If any malformed section lacks a verified replacement.

    Example:

        .. code-block:: python

            repair_pip_notices(Path.cwd())
    """
    root = root.resolve()
    build = root / "_build"
    notices = (build / "PACKAGE-LICENSES").glob("PIP-*-LICENSES.txt")
    targets = (build / "target-deps").glob("*/PIP-LICENSES.txt")
    repairs = {}
    for path in sorted(set(notices).union(targets)):
        # Packman can link unrelated third-party package trees under target-deps.
        if not path.is_file() or path.resolve() != path:
            continue
        content = path.read_bytes()
        if _ERROR_CODE.search(content):
            repairs[path] = _repair_notice(root, path, content)

    # Resolve every replacement before editing any notice.
    for path, content in repairs.items():
        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
            temporary = Path(stream.name)
            try:
                stream.write(content)
                stream.close()
                temporary.chmod(stat.S_IMODE(path.stat().st_mode))
                os.replace(temporary, path)
            finally:
                temporary.unlink(missing_ok=True)
        print(f"Restored pip license text in {path.relative_to(root)}")


def verify_packaged_pip_notices(
    archive: Path,
    build: Path,
    *,
    require_aggregate: bool = True,
    extension_notices: Iterable[tuple[Path, Path]] = (),
) -> None:
    """Verify the repaired aggregate and any requested extension notices in the standalone archive.

    Args:
        archive: Standalone archive produced from this build.
        build: Build directory containing the source aggregate.
        require_aggregate: Whether this build configuration gathers pip license notices.
        extension_notices: Expected archive paths and source files. An empty set forbids native notices.

    Raises:
        NoticeRepairError: If a required notice is missing or an archived copy is malformed,
            differs from its build input, or is present without a build input.

    Example:

        .. code-block:: python

            verify_packaged_pip_notices(Path("isaac-sim-standalone.release.7z"), Path("_build"))
    """

    source = build / _AGGREGATE
    expected = source.read_bytes() if source.is_file() else None
    if expected is None and require_aggregate:
        raise NoticeRepairError(f"{archive.name} has no build aggregate at {source}")
    extension_sources = {path.as_posix(): source for path, source in extension_notices}

    # Extract the entire per-extension notice set so misplaced copies fail verification too.
    patterns = [
        f"{bucket}/*/PACKAGE-LICENSES/extension-dependencies/*" for bucket in ("exts", "extsDeprecated", "extsInternal")
    ]

    import packmanapi

    with tempfile.TemporaryDirectory(prefix="isaacsim-pip-notices-") as directory:
        packmanapi.call_7z_command(
            "x",
            switches=[f"-o{directory}", "-y", *(f"-i!{path}" for path in (*_PACKAGE_NOTICES, *patterns))],
            files=[str(archive)],
        )
        for path in _PACKAGE_NOTICES:
            notice = Path(directory) / path
            if not notice.is_file():
                if expected is not None:
                    raise NoticeRepairError(f"{archive.name} is missing {path}")
                continue
            content = notice.read_bytes()
            if not content.strip() or _ERROR_CODE.search(content) or _ERROR_DOCUMENT.search(content):
                raise NoticeRepairError(f"{archive.name} contains a malformed notice at {path}")
            if expected is None:
                raise NoticeRepairError(f"{archive.name} contains a notice without a build aggregate at {path}")
            if content != expected:
                raise NoticeRepairError(f"{archive.name} contains a stale notice at {path}")
            print(f"Verified {archive.name}: {path} (SHA-256 {hashlib.sha256(content).hexdigest()})")

        for pattern in patterns:
            for notice in Path(directory).glob(pattern):
                relative = notice.relative_to(directory).as_posix()
                if notice.is_file() and relative not in extension_sources:
                    raise NoticeRepairError(f"{archive.name} contains an unexpected extension notice at {relative}")

        for path, source in extension_sources.items():
            notice = Path(directory) / path
            if not notice.is_file():
                raise NoticeRepairError(f"{archive.name} is missing {path}")
            content = notice.read_bytes()
            if content != source.read_bytes():
                raise NoticeRepairError(f"{archive.name} contains a stale notice at {path}")
            print(f"Verified {archive.name}: {path} (SHA-256 {hashlib.sha256(content).hexdigest()})")


def verify_packaged_app_wheel(wheel: Path, cache: Path) -> None:
    """Verify the actual compatibility-check notice shipped in an app wheel.

    Args:
        wheel: Built `isaacsim_app` wheel to inspect.
        cache: Extension cache from the standalone archive used to build the wheel.

    Raises:
        NoticeRepairError: If a required notice is missing, stale, malformed, or duplicated.
    """
    platform = wheel.stem.rsplit("-", 1)[-1]
    if not wheel.name.startswith("isaacsim_app-") or platform not in _WHEEL_KIT_TARGETS:
        raise NoticeRepairError(f"Unexpected app wheel: {wheel.name}")
    kit_target = _WHEEL_KIT_TARGETS[platform]
    prefix = f"isaacsim/exts/{_COMPATIBILITY_CHECK}"
    extension = f"{_COMPATIBILITY_REGISTRY_BUILD}.{kit_target}.r.cp312"
    pybind11 = Path(__file__).resolve().parents[2] / "licenses/kit-native-pybind11-2.11.1-0.txt"
    native_dir = "PACKAGE-LICENSES/extension-dependencies"
    suffix = f"{native_dir}/{pybind11.name}" if kit_target == "la64" else _EXTENSION_NOTICE
    name = f"isaacsim/exts/{extension}/{suffix}"

    with ZipFile(wheel) as archive:
        extension_members = [
            member for member in archive.infolist() if member.filename.startswith((f"{prefix}-", f"{prefix}/"))
        ]
        folders = {member.filename.split("/", 3)[2] for member in extension_members}
        # ARM64 ships the native pybind11 notice instead of the pip aggregate.
        notices = [
            member
            for member in extension_members
            if not member.is_dir()
            and (
                member.filename.endswith((f"/{_EXTENSION_NOTICE}", f"/{pybind11.name}"))
                or f"/{native_dir}/" in member.filename
            )
        ]
        if folders != {extension}:
            raise NoticeRepairError(f"{wheel.name} contains an unexpected compatibility-check payload")
        if len(notices) != 1 or notices[0].filename != name:
            raise NoticeRepairError(f"{wheel.name} must contain exactly one compatibility-check notice at {name}")

        expected = (cache / extension / suffix).read_bytes()
        if kit_target == "la64" and expected != pybind11.read_bytes():
            raise NoticeRepairError(f"{wheel.name} has a stale cached pybind11 notice")
        if notices[0].file_size != len(expected):
            raise NoticeRepairError(f"{wheel.name} contains a stale notice at {name}")
        content = archive.read(notices[0])
        if not content.strip() or _ERROR_CODE.search(content) or _ERROR_DOCUMENT.search(content):
            raise NoticeRepairError(f"{wheel.name} contains a malformed notice at {name}")
        if content != expected:
            raise NoticeRepairError(f"{wheel.name} contains a stale notice at {name}")
        print(f"Verified {wheel.name}: {name} (SHA-256 {hashlib.sha256(content).hexdigest()})")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--app-wheel-dir", type=Path, help="Verify the wheel built into this distribution directory.")
    parser.add_argument("--extscache", type=Path, help="Cache from the standalone archive used to build the app wheel.")
    options = parser.parse_args()
    if (options.app_wheel_dir is None) != (options.extscache is None):
        parser.error("--app-wheel-dir and --extscache must be used together")
    try:
        if options.app_wheel_dir is None:
            repair_pip_notices(Path(__file__).resolve().parents[2])
        else:
            wheels = sorted(options.app_wheel_dir.glob("isaacsim_app-*.whl"))
            if len(wheels) != 1:
                raise NoticeRepairError(f"Expected one isaacsim_app wheel in {options.app_wheel_dir}: {wheels}")
            verify_packaged_app_wheel(wheels[0], options.extscache)
    except (BadZipFile, NoticeRepairError, OSError, UnicodeError) as error:
        sys.exit(f"error: {error}")
