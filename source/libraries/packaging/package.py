#!/usr/bin/env python3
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

"""Create native archives from CMake install components."""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import lzma
import shutil
import subprocess
import sysconfig
import tarfile
from concurrent.futures import ThreadPoolExecutor, as_completed
from contextlib import ExitStack
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Literal, cast

_BUILD_RESOURCES_PATH = Path(__file__).resolve().parents[1] / "build_resources.py"
_BUILD_RESOURCES_SPEC = importlib.util.spec_from_file_location("isaacsim_build_resources", _BUILD_RESOURCES_PATH)
if _BUILD_RESOURCES_SPEC is None or _BUILD_RESOURCES_SPEC.loader is None:
    raise RuntimeError(f"Cannot load build resources from {_BUILD_RESOURCES_PATH}")
_BUILD_RESOURCES = importlib.util.module_from_spec(_BUILD_RESOURCES_SPEC)
_BUILD_RESOURCES_SPEC.loader.exec_module(_BUILD_RESOURCES)

_MANIFEST_CONTRACT_PATH = Path(__file__).resolve().parents[1] / "package_manifest.py"
_MANIFEST_CONTRACT_SPEC = importlib.util.spec_from_file_location("isaacsim_package_manifest", _MANIFEST_CONTRACT_PATH)
if _MANIFEST_CONTRACT_SPEC is None or _MANIFEST_CONTRACT_SPEC.loader is None:
    raise RuntimeError(f"Cannot load package manifest contract: {_MANIFEST_CONTRACT_PATH}")
_MANIFEST_CONTRACT = importlib.util.module_from_spec(_MANIFEST_CONTRACT_SPEC)
_MANIFEST_CONTRACT_SPEC.loader.exec_module(_MANIFEST_CONTRACT)

_NOTICES_PATH = Path(__file__).resolve().parents[1] / "package_notices.py"
_NOTICES_SPEC = importlib.util.spec_from_file_location("isaacsim_package_notices", _NOTICES_PATH)
if _NOTICES_SPEC is None or _NOTICES_SPEC.loader is None:
    raise RuntimeError(f"Cannot load package notices from {_NOTICES_PATH}")
_NOTICES = importlib.util.module_from_spec(_NOTICES_SPEC)
_NOTICES_SPEC.loader.exec_module(_NOTICES)

_ArchiveKind = Literal["runtime", "sdk"]
_FAST_XZ_DICTIONARY_BYTES = 8 * 1024 * 1024
_PHYSX_COMPRESSION_NOTICE_PINS = (
    Path(__file__).resolve().parents[3] / "tools/isaac_build/physx_compression_notice_pins.json"
)


@dataclass(frozen=True, slots=True)
class _ArchiveArguments:
    """Validated native archive command-line arguments.

    Args:
        kind: Native artifact kind to create.
        build_directory: Existing CMake build directory.
        output_directory: Directory that receives the archive.
        group: Distribution package to install.
        config: Optional multi-configuration build name.
        cmake: CMake executable or command name.
        jobs: Maximum number of packages assembled concurrently.
        compression_level: SDK xz compression effort. Levels 0 through 3 use an 8 MiB dictionary.

    """

    #: Native artifact kind to create.
    kind: _ArchiveKind
    #: Existing CMake build directory.
    build_directory: Path
    #: Directory that receives the archive.
    output_directory: Path
    #: Distribution package to install.
    group: str
    #: Optional multi-configuration build name.
    config: str
    #: CMake executable or command name.
    cmake: str
    #: Maximum number of packages assembled concurrently.
    jobs: int = field(default_factory=lambda: _BUILD_RESOURCES.resolve_jobs(default_limit=4))
    #: SDK xz compression effort; runtime gzip keeps its default compression.
    compression_level: int = 6


def _parse_arguments() -> _ArchiveArguments:
    """Parse the native archive command-line arguments.

    Returns:
        Parsed command-line arguments.

    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("runtime", "sdk"))
    parser.add_argument("--build-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument(
        "--group", default="", help="Distribution to package; defaults to all configured distributions."
    )
    parser.add_argument("--config", default="")
    parser.add_argument("--cmake", default="cmake")
    parser.add_argument(
        "-j",
        "--jobs",
        type=int,
        default=None,
        help="Maximum parallel package jobs, capped by the CPU allocation (default: up to four).",
    )
    parser.add_argument(
        "--compression-level",
        type=int,
        choices=range(10),
        default=6,
        help="SDK xz compression effort from 0 to 9 (default: 6); levels 0-3 use an 8 MiB dictionary.",
    )
    parsed = parser.parse_args()
    if parsed.jobs is not None and parsed.jobs < 1:
        parser.error("--jobs must be at least 1")
    try:
        jobs = _BUILD_RESOURCES.resolve_jobs(parsed.jobs, default_limit=4)
    except ValueError as error:
        parser.error(str(error))
    return _ArchiveArguments(
        kind=cast(_ArchiveKind, parsed.kind),
        build_directory=cast(Path, parsed.build_dir),
        output_directory=cast(Path, parsed.output_dir),
        group=cast(str, parsed.group),
        config=cast(str, parsed.config),
        cmake=cast(str, parsed.cmake),
        jobs=jobs,
        compression_level=parsed.compression_level,
    )


def _run_install(arguments: _ArchiveArguments, component: str, prefix: Path) -> None:
    """Install one CMake component into a staging prefix.

    Args:
        arguments: Command-line arguments that select the build and CMake executable.
        component: CMake install component to stage.
        prefix: Directory that receives the installed component.

    """
    command = [
        arguments.cmake,
        "--install",
        str(arguments.build_directory.resolve()),
        "--prefix",
        str(prefix),
        "--component",
        component,
    ]
    if arguments.config:
        command.extend(("--config", arguments.config))
    subprocess.run(command, check=True)


def _get_platform_tag() -> str:
    """Get the normalized platform tag for an archive name.

    Returns:
        Platform identifier with punctuation replaced by underscores.

    """
    return sysconfig.get_platform().replace("-", "_").replace(".", "_")


def _load_manifest(arguments: _ArchiveArguments, stage: Path) -> dict[str, object]:
    """Load and validate the staged distribution manifest.

    Args:
        arguments: Command-line arguments that identify the distribution.
        stage: Installation staging directory.

    Returns:
        Validated distribution manifest.

    Raises:
        RuntimeError: If the manifest identity or version is invalid.

    """
    path = stage / "share" / "isaacsim" / "packages" / arguments.group / "package.json"
    return cast(dict[str, object], _MANIFEST_CONTRACT.load_package_manifest(path, arguments.group))


def _is_runtime_elf(path: Path) -> bool:
    """Identify ELF executables and shared libraries, excluding linkable object files.

    Args:
        path: Regular file to inspect.

    Returns:
        Whether the ELF type is executable or shared-library code.
    """
    with path.open("rb") as stream:
        header = stream.read(18)
    return header[:4] == b"\x7fELF" and int.from_bytes(
        header[16:18], "little" if header[5:6] == b"\x01" else "big"
    ) in (2, 3)


def _strip_release_elf_files(arguments: _ArchiveArguments, stage: Path) -> None:
    """Remove non-runtime symbols from staged Release binaries using the configured toolchain.

    Args:
        arguments: Build directory and selected configuration.
        stage: Installed payload to optimize without changing build outputs.

    Raises:
        RuntimeError: The configured build does not define ``CMAKE_STRIP`` for a Release configuration.
    """
    elf_files = []
    for path in stage.rglob("*"):
        if "/isaacsim/application_runtime/runtime/electron/" in f"/{path.relative_to(stage).as_posix()}":
            continue
        if path.is_symlink() or not path.is_file():
            continue
        if _is_runtime_elf(path):
            elf_files.append(path)
    if not elf_files:
        return

    cache = dict(
        line.split("=", 1)
        for line in (arguments.build_directory / "CMakeCache.txt").read_text(encoding="utf-8").splitlines()
        if line.startswith(("CMAKE_BUILD_TYPE:", "CMAKE_STRIP:"))
    )
    configuration = arguments.config or cache.get("CMAKE_BUILD_TYPE:STRING", "")
    if configuration.lower() != "release":
        return
    strip = cache.get("CMAKE_STRIP:FILEPATH")
    if not strip:
        raise RuntimeError("Release archive assembly requires CMAKE_STRIP in the configured build")
    for path in elf_files:
        subprocess.run([strip, "--strip-unneeded", "--preserve-dates", str(path)], check=True)


def _install_reviewed_physx_notices(stage: Path) -> None:
    """Install compression attribution for a verified staged PhysX plugin.

    Args:
        stage: Native archive staging directory after binary stripping.

    Raises:
        RuntimeError: An installed notice conflicts with the reviewed text.
    """
    pins = json.loads(_PHYSX_COMPRESSION_NOTICE_PINS.read_text(encoding="utf-8"))
    platform = sysconfig.get_platform()
    if platform == "win-amd64":
        platform = "windows-x86_64"
    for pin in pins["sdk_copies"]:
        if pin["platform"] != platform:
            continue
        plugin = stage / pin["sdk_member"]
        if plugin.is_symlink() or not plugin.is_file():
            continue
        with plugin.open("rb") as binary:
            if hashlib.file_digest(binary, "sha256").hexdigest() == pin["binary_sha256"]:
                break
    else:
        return
    destination = stage / "share" / "licenses" / pins["package_group"]
    destination.mkdir(parents=True, exist_ok=True)
    for component in pins["components"]:
        if platform not in component["platforms"]:
            continue
        path = destination / component["notice_file"]
        text = ("\n".join(component["notice"]) + "\n").encode("utf-8")
        if path.is_symlink() or (path.exists() and path.read_bytes() != text):
            raise RuntimeError(f"PhysX compression notice conflicts with a staged file: {path}")
        path.write_bytes(text)


def _create_native_archive(arguments: _ArchiveArguments, stage: Path) -> tuple[Path, dict[str, object]]:
    """Create a native runtime or SDK archive.

    Args:
        arguments: Command-line arguments that select the archive contents.
        stage: Temporary installation staging directory.

    Returns:
        Created archive path and its storage measurements.

    Raises:
        FileExistsError: A staged file already uses the archive-root notice or distribution license name.
        RuntimeError: The validated distribution version is not a string.
    """
    _run_install(arguments, f"{arguments.group}-runtime", stage)
    if arguments.kind == "sdk":
        _run_install(arguments, f"{arguments.group}-development", stage)

    _strip_release_elf_files(arguments, stage)
    if arguments.group == "isaacsim_physics_engines_physx":
        _install_reviewed_physx_notices(stage)
    notice = _NOTICES.write_package_notices(stage, arguments.group)
    if notice is not None:
        # SDKs can be extracted together into one prefix.
        with (stage / f"THIRD-PARTY-{arguments.group}.txt").open("xb") as output_notice:
            output_notice.write(notice)
    if arguments.kind == "sdk":
        _NOTICES.write_project_license(stage, arguments.group)
    manifest = _load_manifest(arguments, stage)
    version = manifest["version"]
    if not isinstance(version, str):
        raise RuntimeError("The validated distribution version is not a string")
    compression = "xz" if arguments.kind == "sdk" else "gz"
    name = f"{arguments.group}-{version}-{_get_platform_tag()}-{arguments.kind}.tar.{compression}"
    output = arguments.output_directory / name
    binaries: dict[tuple[object, ...], str] = {}

    def link_duplicate_binary(member: tarfile.TarInfo) -> tarfile.TarInfo:
        """Encode identical runtime binaries with matching metadata as archive-local hardlinks.

        Args:
            member: Archive member being added.

        Returns:
            Original member or a hardlink to its earlier identical payload.
        """
        path = stage / member.name
        if member.isfile() and _is_runtime_elf(path):
            with path.open("rb") as stream:
                digest = hashlib.file_digest(stream, "sha256").digest()
            key = (path.parent, member.mode, member.uid, member.gid, member.mtime, member.uname, member.gname, digest)
            original = binaries.setdefault(key, member.name)
            if original != member.name:
                member.type = tarfile.LNKTYPE
                member.linkname = original
                member.size = 0
        return member

    compression_options = {}
    if arguments.kind == "sdk":
        compression_options = {"preset": arguments.compression_level}
        if arguments.compression_level <= 3:
            # Keep long-distance matches while using the faster match search of low presets.
            compression_options = {
                "filters": [
                    {
                        "id": lzma.FILTER_LZMA2,
                        "preset": arguments.compression_level,
                        "dict_size": _FAST_XZ_DICTIONARY_BYTES,
                    }
                ]
            }
    with ExitStack() as stack:
        if arguments.kind == "sdk":
            stream = stack.enter_context(lzma.open(output, "wb", **compression_options))
            archive = stack.enter_context(tarfile.open(fileobj=stream, mode="w"))
        else:
            archive = stack.enter_context(tarfile.open(output, "w:gz"))
        for path in sorted(stage.rglob("*")):
            archive.add(path, arcname=path.relative_to(stage), recursive=False, filter=link_duplicate_binary)
        # Tar members already describe the stripped payload and hardlink aliases.
        # Count each stored file once without decompressing the finished archive.
        installed_size = sum(member.size for member in archive.members if member.isfile())
        file_count = sum(member.isfile() or member.islnk() or member.issym() for member in archive.members)
    return output, {
        "name": arguments.group,
        "version": version,
        "dependencies": manifest["dependencies"],
        "filename": output.name,
        "size_bytes": output.stat().st_size,
        "installed_size_bytes": installed_size,
        "file_count": file_count,
    }


def _package(arguments: _ArchiveArguments) -> dict[str, object]:
    """Stage and archive one distribution, then remove its staging directory.

    Args:
        arguments: Distribution and build configuration to package.

    Returns:
        Storage measurements for the created archive.
    """
    arguments.output_directory.mkdir(parents=True, exist_ok=True)
    stage = arguments.output_directory / ".staging" / f"{arguments.group}-{arguments.kind}"
    shutil.rmtree(stage, ignore_errors=True)
    stage.mkdir(parents=True)

    try:
        output, metrics = _create_native_archive(arguments, stage)
    finally:
        shutil.rmtree(stage, ignore_errors=True)

    print(output)
    return metrics


def _main() -> int:
    """Package the selected distribution or every configured distribution.

    Returns:
        Zero after all selected archives are created.

    Raises:
        RuntimeError: The build directory contains no configured packages.
    """
    arguments = _parse_arguments()
    groups = (
        [arguments.group]
        if arguments.group
        else [path.parent.name for path in sorted((arguments.build_directory / "packages").glob("*/package.json"))]
    )
    if not groups:
        raise RuntimeError(f"No configured packages in {arguments.build_directory / 'packages'}")
    executor = ThreadPoolExecutor(max_workers=min(arguments.jobs, len(groups)))
    try:
        futures = [executor.submit(_package, replace(arguments, group=group)) for group in groups]
        for future in as_completed(futures):
            future.result()
        rows = [future.result() for future in futures]
    finally:
        executor.shutdown(wait=True, cancel_futures=True)
        # Remove the shared staging parent only after every worker has finished.
        try:
            (arguments.output_directory / ".staging").rmdir()
        except OSError:
            pass
    if arguments.kind == "sdk":
        report = {
            "schema_version": 2,
            "platform": _get_platform_tag(),
            "sdks": rows,
            "totals": {
                key: sum(int(row[key]) for row in rows) for key in ("size_bytes", "installed_size_bytes", "file_count")
            },
        }
        metrics_path = arguments.output_directory / "sdk_sizes.json"
        temporary_path = metrics_path.with_suffix(".json.tmp")
        temporary_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        temporary_path.replace(metrics_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(_main())
