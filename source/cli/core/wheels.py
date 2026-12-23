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

"""Exact published wheels in one reusable environment for all example sources."""

from __future__ import annotations

import asyncio
import bz2
import contextlib
import gzip
import hashlib
import json
import lzma
import netrc
import os
import re
import shutil
import subprocess
import sys
import sysconfig
import tarfile
import tempfile
import uuid
from base64 import b64encode
from collections.abc import Callable, Collection, Iterator, Sequence
from contextlib import AbstractContextManager
from dataclasses import replace
from functools import cached_property
from html.parser import HTMLParser
from pathlib import Path
from typing import BinaryIO
from urllib.parse import unquote, urljoin, urlsplit
from urllib.request import Request, urlopen

import packaging
from isaacsim_cli.core.backend import LocalBackend
from isaacsim_cli.core.models import (
    DEFAULT_PYTHON,
    DEFAULT_USD_VARIANT,
    PYTHON_VERSION,
    RUNNER_PYTHON,
    BackendError,
    Catalog,
    Example,
    ExampleRequest,
    Readiness,
)
from isaacsim_cli.core.process import PosixProcess, start_process, stop_process
from isaacsim_cli.core.release import decode_release_catalog, release_selections
from isaacsim_cli.core.workspace import (
    add_examples,
    load_saved_release,
    load_workspace,
    local_wheels_version,
    workspace_lock,
    write_json,
)
from packaging.requirements import InvalidRequirement, Requirement
from packaging.tags import Tag, parse_tag, sys_tags
from packaging.utils import InvalidWheelFilename, canonicalize_name, parse_wheel_filename
from packaging.version import Version

_NATIVE_GUIDANCE = (
    "This workspace has no native SDK download metadata. Create a new workspace with the updated CLI,\n"
    "or supply an installed SDK with --sdk-prefix PATH or CMAKE_PREFIX_PATH."
)
# Match the standalone publisher's member, payload, and manifest limits. The
# decoded stream allows extra space for tar headers, padding, and metadata.
_SDK_MAX_DOWNLOAD_BYTES = 1024**3
_SDK_MAX_MEMBERS = 200_000
_SDK_MAX_EXPANDED_BYTES = 8 * 1024**3
_SDK_MAX_TAR_BYTES = 9 * 1024**3
_SDK_MAX_METADATA_BYTES = 1024**2
_SDK_MAX_MANIFEST_BYTES = 1024**2


class _SdkTarReader:
    """Limit tar parsing reads and seeks on the decoded stream."""

    def __init__(self, stream: BinaryIO) -> None:
        self._stream = stream

    def read(self, size: int) -> bytes:
        if not 0 <= size <= _SDK_MAX_METADATA_BYTES:
            raise ValueError("SDK archive metadata exceeds its size limit")
        if self.tell() + size > _SDK_MAX_TAR_BYTES:
            raise ValueError("SDK archive exceeds its decoded size limit")
        return self._stream.read(size)

    def seek(self, offset: int) -> int:
        if not 0 <= offset <= _SDK_MAX_TAR_BYTES:
            raise ValueError("SDK archive exceeds its decoded size limit")
        return self._stream.seek(offset)

    def tell(self) -> int:
        return self._stream.tell()


@contextlib.contextmanager
def _open_sdk_archive(path: Path) -> Iterator[tarfile.TarFile]:
    with path.open("rb") as raw, contextlib.ExitStack() as stack:
        header = raw.peek(6)
        if header.startswith(b"\xfd7zXZ\x00"):
            decoded = stack.enter_context(lzma.LZMAFile(raw))
        elif header.startswith(b"\x1f\x8b"):
            decoded = stack.enter_context(gzip.GzipFile(fileobj=raw))
        elif header.startswith(b"BZh"):
            decoded = stack.enter_context(bz2.BZ2File(raw))
        else:
            decoded = raw
        with tarfile.TarFile(fileobj=_SdkTarReader(decoded), mode="r") as archive:
            yield archive


def _validate_sdk_archive(
    archive: tarfile.TarFile, prefix: Path, name: str, version: str
) -> tuple[list[tarfile.TarInfo], tarfile.TarInfo]:
    manifest_name = f"share/isaacsim/packages/{name}/package.json"
    package = None
    members = []
    expanded_bytes = 0
    largest_file = 0
    links = 0
    for count, member in enumerate(archive, start=1):
        expanded_bytes += member.size
        if member.isfile():
            largest_file = max(largest_file, member.size)
        if member.islnk() or member.issym():
            links += 1
        # tarfile can copy the target when the filesystem cannot create a link.
        if (
            count > _SDK_MAX_MEMBERS
            or member.size < 0
            or expanded_bytes + links * largest_file > _SDK_MAX_EXPANDED_BYTES
        ):
            raise ValueError("SDK archive exceeds its member count or expanded size limit")
        tarfile.data_filter(member, str(prefix))
        if member.name == manifest_name:
            if package is not None or not member.isfile() or member.size > _SDK_MAX_MANIFEST_BYTES:
                raise ValueError("SDK archive has an invalid or duplicate manifest")
            package = member
        else:
            members.append(member)
    if package is None:
        raise ValueError("SDK archive is missing its manifest")
    with archive.extractfile(package) as manifest_file:
        manifest = json.load(manifest_file)
    if (
        not isinstance(manifest, dict)
        or manifest.get("name") != name
        or manifest.get("version") != version
        or manifest.get("complete") is not True
    ):
        raise ValueError("SDK manifest does not match the selected package and version")
    return members, package


class _Links(HTMLParser):
    def __init__(self) -> None:
        super().__init__()
        self.links: list[str] = []

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        if tag == "a":
            self.links.extend(value for key, value in attrs if key == "href" and value)


def _open_artifact(url: str) -> AbstractContextManager[BinaryIO]:
    """Open a wheel index or SDK URL using credentials explicitly listed for its HTTPS host.

    Args:
        url: Wheel index or SDK URL.

    Returns:
        Response context manager for the download.

    Raises:
        BackendError: The explicitly configured credentials file could not be read.
    """
    parsed = urlsplit(url)
    if parsed.scheme != "https" or parsed.port not in (None, 443):
        return urlopen(url, timeout=30)

    request = Request(url)
    override = os.environ.get("NETRC")
    candidates = [Path(override)] if override else [Path.home() / name for name in (".netrc", "_netrc")]
    for path in candidates:
        try:
            credentials = netrc.netrc(str(path))
        except (OSError, netrc.NetrcParseError):
            if override:
                raise BackendError("Cannot read the download credentials file.") from None
            continue
        login = credentials.hosts.get(parsed.hostname or "")
        if login:
            user, _, password = login
            encoded = b64encode(f"{user}:{password}".encode()).decode("ascii")
            # urllib omits unredirected headers when constructing a redirect request.
            request.add_unredirected_header("Authorization", f"Basic {encoded}")
        break
    return urlopen(request, timeout=30)


def _schema_url(index: str, name: str, version: str, variant: str) -> str:
    """Select an exact wheel build tag, which pip version constraints cannot express.

    Args:
        index: Simple package index URL.
        name: Published distribution name.
        version: Exact published library version.
        variant: USD wheel build tag.

    Returns:
        URL of the wheel matching the exact version and build tag.

    Raises:
        BackendError: The wheel index cannot be read, does not list exactly one matching wheel, or the URL is not
            HTTPS or file.
    """
    page = f"{index.rstrip('/')}/{name}/" + ("index.html" if urlsplit(index).scheme == "file" else "")
    parser = _Links()
    try:
        with _open_artifact(page) as response:
            parser.feed(response.read().decode("utf-8"))
    except OSError as error:
        raise BackendError(f"Cannot read wheel index for {name}: {error}") from error
    filename = f"{name.replace('-', '_')}-{version}-{variant}-py3-none-any.whl"
    matches = {
        urljoin(page, link) for link in parser.links if unquote(urlsplit(link).path).rsplit("/", 1)[-1] == filename
    }
    if len(matches) != 1:
        raise BackendError(f"Expected one {filename} at {page}; found {len(matches)}.")
    url = matches.pop()
    if urlsplit(url).scheme not in {"https", "file"}:
        raise BackendError("Use an HTTPS or file wheel URL.")
    return url


_VALIDATE_TIMEOUT_SECONDS = 600

_PROBE = f"""
import importlib.metadata as metadata, json, pathlib, subprocess, sys
from packaging.requirements import Requirement
from packaging.version import Version
version, variant, required, external, wheel_versions, allow_incompatible = json.loads(sys.argv[1])
if sys.version_info[:2] != {RUNNER_PYTHON}:
    raise RuntimeError('Published wheels require Python {PYTHON_VERSION}')
for spec in external:
    requirement = Requirement(spec)
    if not requirement.url and not requirement.specifier.contains(metadata.version(requirement.name)):
        raise RuntimeError('Unsatisfied dependency: ' + spec)
for name, expected in wheel_versions.items():
    if Version(metadata.version(name)) != Version(expected):
        raise RuntimeError('Unexpected override wheel version: ' + name)
for name in required:
    distribution = metadata.distribution(name)
    extras = required[name]
    declared = distribution.metadata.get_all('Provides-Extra', [])
    if missing := set(extras) - set(declared):
        raise RuntimeError(name + ' does not provide requested extras: ' + ', '.join(sorted(missing)))
    for value in distribution.requires or []:
        dependency = Requirement(value)
        if dependency.marker is None or any(
            dependency.marker.evaluate({{'extra': extra}}) for extra in ['', *extras]
        ):
            actual = metadata.version(dependency.name)
            if not allow_incompatible and not dependency.url and not dependency.specifier.contains(actual, prereleases=True):
                raise RuntimeError('Unsatisfied dependency: ' + value)
    if Version(distribution.version) != Version(version):
        raise RuntimeError(name + ' has version ' + distribution.version + ', expected ' + version)
    if name.endswith('-schema') and ('Build: ' + variant) not in (distribution.read_text('WHEEL') or '').splitlines():
        raise RuntimeError(name + ' does not match USD variant ' + variant)
    manifests = [item for item in distribution.files or () if item.match('share/isaacsim/packages/*/package.json')]
    if not manifests:
        raise RuntimeError(name + ' has no runtime package manifest')
    for item in manifests:
        for module in json.loads(pathlib.Path(distribution.locate_file(item)).read_text())['python_imports']:
            # Incompatible native runtimes must be checked in separate processes.
            subprocess.run([sys.executable, '-I', '-c',
                            'import importlib, sys; importlib.import_module(sys.argv[1])', module], check=True)
"""


def _state_extras(package_extras: dict[str, tuple[str, ...]]) -> dict[str, list[str]]:
    """Serialize selected extras, keeping older workspaces without extras compatible."""
    return {name: list(extras) for name, extras in package_extras.items() if extras}


def resolve_package_extras(modules: list[dict], packages: dict, surface: str) -> dict[str, tuple[str, ...]]:
    """Expand package requirements, retaining the union of requested extras.

    Args:
        modules: Direct module requirements with names, surfaces, and optional extras.
        packages: Published internal dependency declarations.
        surface: Python or native SDK consumption surface.

    Returns:
        Internal package names mapped to their selected Python extras.

    Raises:
        BackendError: A package, extra, or dependency declaration is invalid.
    """
    pending = [
        (
            canonicalize_name(item["name"]),
            set(item.get("extras", ())) if surface == "python" else set(),
        )
        for item in modules
        if surface in item["surfaces"]
    ]
    selected: dict[str, set[str]] = {}
    while pending:
        name, extras = pending.pop()
        if name not in packages:
            raise BackendError(f"No published package declaration for {name}.")
        optional = packages[name].get("optional_dependencies", {})
        if unknown := extras - optional.keys():
            raise BackendError(f"Package {name} does not declare extras: {', '.join(sorted(unknown))}.")
        if name in selected and extras <= selected[name]:
            continue
        selected.setdefault(name, set()).update(extras)
        dependencies = list(packages[name]["dependencies"])
        if surface == "python":
            for extra in selected[name]:
                dependencies.extend(optional[extra])
        for value in dependencies:
            try:
                requirement = Requirement(value)
            except InvalidRequirement as error:
                raise BackendError(f"Invalid internal dependency for {name}: {value}.") from error
            if requirement.marker or requirement.url or requirement.specifier:
                raise BackendError(f"Internal catalog dependencies must use a package name and extras: {value}.")
            pending.append(
                (
                    canonicalize_name(requirement.name),
                    set(requirement.extras) if surface == "python" else set(),
                )
            )
    return {name: tuple(sorted(extras)) for name, extras in sorted(selected.items())}


def host_platform(python: str = sys.executable) -> str:
    """Return the platform of a Python interpreter in release-catalog notation.

    The interpreter, not the CPU, decides which wheels install: x64 Python on Windows ARM uses ``win_amd64``.

    Args:
        python: Interpreter that installs the wheels.

    Returns:
        Operating system and architecture tag, such as ``linux_x86_64`` or ``win_amd64``.

    Raises:
        BackendError: The interpreter cannot run.
    """
    name = sysconfig.get_platform()
    if Path(python).resolve() != Path(sys.executable).resolve():
        query = [python, "-I", "-c", "import sysconfig; print(sysconfig.get_platform())"]
        try:
            name = subprocess.run(query, capture_output=True, text=True, check=True).stdout.strip()
        except (OSError, subprocess.CalledProcessError) as error:
            raise BackendError(f"Cannot run Python {python}: {error}") from None
    return name.replace("-", "_").replace("arm64", "aarch64")


_TAGS_MARKER = "isaacsim-cli-interpreter-tags:"
_TAGS_TIMEOUT_SECONDS = 60
_TAGS_QUERY = f"""
import importlib.util, json, sys
# Load the CLI's packaging copy even when the interpreter has its own, possibly older, packaging.
spec = importlib.util.spec_from_file_location(
    "packaging", sys.argv[1] + "/__init__.py", submodule_search_locations=[sys.argv[1]]
)
module = importlib.util.module_from_spec(spec)
sys.modules["packaging"] = module
spec.loader.exec_module(module)
from packaging.tags import sys_tags
# Wrappers and site hooks may print first; the result is the line after the marker.
result = {{"version": list(sys.version_info[:2]), "tags": [str(tag) for tag in sys_tags()]}}
print("\\n{_TAGS_MARKER}" + json.dumps(result), flush=True)
"""


async def interpreter_tags(
    python: str = sys.executable,
    *,
    root: Path | None = None,
    environment: dict[str, str] | None = None,
    timeout: float = _TAGS_TIMEOUT_SECONDS,
) -> tuple[tuple[int, int], tuple[Tag, ...]]:
    """Return the version of a Python interpreter and the wheel tags it installs, most preferred first.

    The tags are computed by ``packaging.tags`` inside that interpreter, as pip computes them. The probe is an owned
    subprocess that is stopped on timeout or cancellation.

    Args:
        python: Interpreter that installs the wheels.
        root: Working directory for the probe, or None for the current directory.
        environment: Environment for the probe, or None for the current environment.
        timeout: Seconds the probe may run.

    Returns:
        Major and minor version, and the supported wheel tags of the interpreter.

    Raises:
        BackendError: The interpreter cannot run, times out, or does not report its version and tags.
    """
    if Path(python).resolve() == Path(sys.executable).resolve():
        return (sys.version_info.major, sys.version_info.minor), tuple(sys_tags())
    query = [python, "-I", "-B", "-c", _TAGS_QUERY, str(Path(packaging.__file__).resolve().parent)]
    with tempfile.TemporaryFile() as errors:
        process = await start_process(
            query, root or Path.cwd(), dict(os.environ) if environment is None else environment, stderr=errors
        )
        try:
            output, _ = await asyncio.wait_for(process.communicate(), timeout=timeout)
        except BaseException as error:
            await stop_process(process)
            if isinstance(error, asyncio.TimeoutError):
                raise BackendError(f"Python {python} did not report its wheel tags within {timeout} seconds.") from None
            raise
        finally:
            if isinstance(process, PosixProcess):
                process.reap()
        errors.seek(0)
        diagnostics = errors.read().decode("utf-8", errors="replace")[-4000:].strip()
    if process.returncode:
        raise BackendError(f"Cannot run Python {python}: {diagnostics or f'exit code {process.returncode}'}")
    _, marker, result = output.decode("utf-8", errors="replace").rpartition(_TAGS_MARKER)
    if not marker:
        raise BackendError(f"Python {python} did not report its version and wheel tags.")
    try:
        document = json.loads(result.splitlines()[0])
        major, minor = (int(part) for part in document["version"])
        tags = tuple(tag for text in document["tags"] for tag in parse_tag(text))
    except (ValueError, KeyError, TypeError, IndexError) as error:
        raise BackendError(f"Python {python} did not report its version and wheel tags: {error}") from None
    return (major, minor), tags


def local_wheel(wheels: Path, name: str, version: str, build: str, supported: Sequence[Tag]) -> Path:
    """Select the one wheel of a distribution in a directory that an interpreter can install.

    Args:
        wheels: Directory of library wheels.
        name: Distribution name.
        version: Exact library version.
        build: Wheel build tag, such as a USD variant, or an empty string for wheels without one.
        supported: Wheel tags the target interpreter installs, most preferred first.

    Returns:
        Path of the matching wheel.

    Raises:
        BackendError: No wheel, or more than one wheel, matches the distribution, version, build tag and
            interpreter.
    """
    expected_build = parse_wheel_filename(f"x-0-{build}-py3-none-any.whl")[2] if build else ()
    candidates = []
    for path in sorted(wheels.glob("*.whl")):
        if not path.is_file():
            continue
        try:
            wheel_name, wheel_version, wheel_build, tags = parse_wheel_filename(path.name)
        except InvalidWheelFilename:
            continue
        if wheel_name == canonicalize_name(name) and wheel_version == Version(version):
            candidates.append((path, wheel_build, tags))
    searched = f"{name} {version} " + (f"with build tag {build}" if build else "without a build tag")
    matching = [(path, tags) for path, wheel_build, tags in candidates if wheel_build == expected_build]
    if not matching:
        found = ", ".join(path.name for path, _, _ in candidates) or "no wheels of that version"
        raise BackendError(f"No wheel for {searched} in {wheels}; found {found}.")
    compatible = [path for path, tags in matching if not tags.isdisjoint(supported)]
    if not compatible:
        preferred = str(supported[0]) if supported else "none"
        raise BackendError(
            f"No wheel for {searched} in {wheels} installs on the workspace Python (preferred tag {preferred}); "
            f"found {', '.join(path.name for path, _ in matching)}."
        )
    if len(compatible) > 1:
        raise BackendError(
            f"Expected one installable wheel for {searched} in {wheels}; "
            f"found {', '.join(path.name for path in compatible)}. Remove the extra wheels."
        )
    return compatible[0]


class WheelBackend(LocalBackend):
    """Update one workspace environment and mark it ready only after validation.

    Args:
        root: Checkout or workspace root.
        python: Interpreter used for workspace operations.
        config: Build configuration to select.
        usd_variant: USD wheel build tag.
        workspace: Directory holding saved workspace metadata.
        release: Saved release catalog.
        version: Version of the workspace packages.
        wheels: Directory of local library wheels, or None to install published wheels.
    """

    def __init__(
        self,
        root: Path,
        python: str = DEFAULT_PYTHON,
        config: str = "Release",
        *,
        usd_variant: str = DEFAULT_USD_VARIANT,
        workspace: Path,
        release: dict,
        version: str,
        wheels: Path | None = None,
    ) -> None:
        if python == DEFAULT_PYTHON and sys.version_info[:2] == RUNNER_PYTHON:
            python = sys.executable
        self._release_sources = root.resolve() == workspace.resolve()
        self.standalone = False
        super().__init__(root, python, config, require_worker=False)
        self.worker = Path(__file__).resolve().parent / "_worker.py"
        if not self.worker.is_file():
            raise BackendError("The CLI worker bundle is missing. Reinstall isaacsim-cli.")
        self.bootstrap_python = str(Path(shutil.which(self.python) or self.python).absolute())
        self.sdk_prefixes = [
            str(Path(path).expanduser().resolve())
            for path in os.environ.get("CMAKE_PREFIX_PATH", "").split(os.pathsep)
            if path
        ]
        self.version, self.usd_variant, self.release, self.wheels = version, usd_variant, release, wheels
        self.index_url = release["index_url"].rstrip("/")
        self.workspace_path = workspace
        self.storage = workspace / ".isaacsim"
        self.active_path = self.storage / "active.json"
        self._operation_task: asyncio.Task | None = None
        self._validated: dict | None = None
        self._refresh()

    @cached_property
    def platform_tag(self) -> str:
        """Release platform of the interpreter that creates the workspace environment."""
        return host_platform(self.bootstrap_python)

    @property
    def sdk_directory(self) -> Path:
        """Native SDK directory for the saved version and platform."""
        return self.storage / "sdks" / self.version / self.platform_tag

    @classmethod
    def from_workspace(cls, root: Path, python: str = DEFAULT_PYTHON) -> WheelBackend:
        """Open saved release/source choices without downloading or mutating them.

        Args:
            root: Checkout or workspace root.
            python: Interpreter used for workspace operations.

        Returns:
            Backend using the saved workspace choices.

        Raises:
            BackendError: The workspace manifest is invalid or does not match its saved release.
        """
        root = root.expanduser().resolve()
        manifest, release = load_workspace(root), load_saved_release(root)
        source = manifest.get("source")

        def saved_path(value: object, field: str) -> Path:
            if not isinstance(value, str) or not value or "\0" in value:
                raise BackendError(f"Invalid workspace.json: expected a nonempty path for {field}.")
            try:
                return Path(value).expanduser().resolve()
            except (OSError, RuntimeError, ValueError) as error:
                raise BackendError(f"Invalid workspace.json: cannot resolve {field}: {error}") from error

        config = manifest.get("config")
        if not isinstance(config, str):
            raise BackendError("Invalid workspace.json: expected a build configuration.")
        try:
            usd_variant, version = manifest["usd_variant"], manifest["version"]
            Version(version)
        except (KeyError, TypeError, ValueError) as error:
            raise BackendError("Invalid workspace.json: missing or invalid version or usd_variant.") from error
        source_root = saved_path(source.get("path"), "source.path") if source else root
        wheels = saved_path(manifest["wheels"], "wheels") if "wheels" in manifest else None
        if usd_variant not in release["usd_variants"] or (wheels is None and version != release["version"]):
            raise BackendError("The workspace configuration does not match its saved release.")
        try:
            if wheels is not None and not wheels.is_dir():
                raise BackendError(f"The wheels directory of this workspace is missing: {wheels}")
        except OSError as error:
            raise BackendError(f"Cannot access the wheels directory {wheels}: {error}") from error
        backend = cls(
            source_root,
            python,
            config,
            usd_variant=usd_variant,
            workspace=root,
            release=release,
            version=version,
            wheels=wheels,
        )
        # An example directory can be its own workspace, so the saved source, not the root, marks release sources.
        backend._release_sources = source is None
        backend.standalone = source is not None and source.get("standalone") is True
        backend.label = f"Workspace · {root} · {backend.version} · {backend.usd_variant}"
        if source:
            backend.label += f" · local · {backend.root} (unverified pairing)"
        return backend

    @contextlib.contextmanager
    def operation(self) -> Iterator[None]:
        """Hold one reentrant task-owned lock across preparation and execution.

        Yields:
            None while the workspace operation lock is held.
        """
        task = asyncio.current_task()
        if task is self._operation_task and task is not None:
            yield
            return
        with workspace_lock(self.workspace_path):
            self._operation_task = task
            self._validated = None
            try:
                self._refresh()
                yield
            finally:
                self._operation_task = None
                self._validated = None

    def _select_environment(self, environment: Path) -> None:
        self.environment, self.build_root = environment, environment / "examples"
        self.python = str(environment / "venv" / ("Scripts/python.exe" if os.name == "nt" else "bin/python"))

    def _refresh(self) -> None:
        self.state = None
        try:
            if self.active_path.exists():
                if not self.active_path.is_file():
                    raise BackendError(f"Expected a regular file for the preparation state: {self.active_path}")
                self.state = json.loads(self.active_path.read_text())
                identifier = self.state["environment"]
                if (
                    self.state["schema_version"] != 1
                    or uuid.UUID(hex=identifier).hex != identifier
                    or type(self.state["ready"]) is not bool
                    or not isinstance(self.state["examples"], list)
                    or not all(isinstance(item, str) for item in self.state["examples"])
                    or not isinstance(self.state["sdk_prefixes"], list)
                    or not all(isinstance(item, str) for item in self.state["sdk_prefixes"])
                    or not isinstance(self.state["python_overrides"], dict)
                    or not isinstance(self.state["package_extras"], dict)
                    or not isinstance(self.state["wheels"], dict)
                    or type(self.state["allow_incompatible_dependencies"]) is not bool
                ):
                    raise ValueError("Invalid preparation state")
        except OSError as error:
            raise BackendError(f"Cannot read workspace preparation state: {error}") from error
        except (KeyError, TypeError, ValueError, AttributeError, RecursionError):
            # Preparation state is disposable; rebuild instead of interpreting stale fields.
            self.state = None
        self._select_environment(self.storage / "envs" / (self.state["environment"] if self.state else "unprepared"))

    def _wheel_fingerprint(self) -> dict[str, int]:
        try:
            return {path.name: path.stat().st_mtime_ns for path in self.wheels.glob("*.whl")} if self.wheels else {}
        except OSError as error:
            raise BackendError(f"Cannot inspect local wheels: {error}") from error

    def _activate(self, state: dict) -> None:
        if state == self.state:
            return
        write_json(self.active_path, state)
        self.state = state
        self._select_environment(self.storage / "envs" / state["environment"])

    def _remove_abandoned_environments(self) -> None:
        for environment in (self.storage / "envs").iterdir():
            if environment != self.environment:
                shutil.rmtree(environment, ignore_errors=True)

    def _environment(self) -> dict[str, str]:
        environment = super()._environment()
        isolated = (
            "PYTHONPATH PYTHONHOME LD_LIBRARY_PATH DYLD_LIBRARY_PATH CMAKE_PREFIX_PATH "
            "ISAACSIM_EXAMPLES_DEVELOPER_ENVIRONMENT VIRTUAL_ENV PIP_TARGET PIP_PREFIX PIP_USER"
        )
        for name in isolated.split():
            environment.pop(name, None)
        environment.update(
            PYTHONNOUSERSITE="1", PIP_CONFIG_FILE=os.environ.get("ISAACSIM_PIP_CONFIG_FILE") or os.devnull
        )
        if prefixes := self._sdk_paths():
            environment["CMAKE_PREFIX_PATH"] = os.pathsep.join(prefixes)
        paths = environment.get("PATH", os.defpath).split(os.pathsep)
        paths = [part for part in paths if not Path(part).resolve().is_relative_to(self.root)]
        environment["PATH"] = os.pathsep.join([str(Path(self.python).parent), *paths])
        return environment

    def _request(self, operation: str, selectors: Sequence[str] = (), **values: object) -> ExampleRequest:
        # Listing and requirements run before the environment exists, so they use the host interpreter.
        installed = operation not in {"list", "requirements"}
        return super()._request(
            operation,
            selectors,
            environment="installed" if installed else None,
            allow_partial_series=True,
            workspace=str(self.workspace_path),
            standalone=self.standalone,
            sdk_prefixes=tuple(self.sdk_prefixes),
            build_root=str(self.build_root) if installed else None,
            active_python_dependencies=installed,
            python_overrides=self.overrides if operation != "list" else (),
            allow_incompatible_dependencies=self.allow_incompatible and operation != "list",
            **values,
        )

    def _command(self, request: ExampleRequest, request_path: Path) -> list[str]:
        installed = request.operation not in {"list", "requirements"}
        return [self.python if installed else sys.executable, "-I", "-u", str(self.worker), str(request_path)]

    def capabilities(self, example: Example) -> frozenset[str]:
        """Return actions supported by the example and available SDK metadata.

        Args:
            example: Example whose supported actions are requested.

        Returns:
            Supported action names for the example.
        """
        surfaces = {surface for requirement in example.module_requirements for surface in requirement.surfaces}
        if self._lacks_native_sdk(surfaces, example.system_requirements):
            return frozenset()
        return super().capabilities(example)

    async def discover(self) -> Catalog:
        """List the complete release, with downloaded and custom metadata from the live sources.

        Returns:
            Examples and series available from the selected sources.
        """
        with self.operation():
            if not self._release_sources:
                return await super().discover()
            catalog = decode_release_catalog(self.release)
            local = await super().discover()
            examples = {item.id: item for item in catalog.examples}
            examples.update({item.id: item for item in local.examples})
            series = {item.id: item for item in catalog.series}
            series.update({item.id: item for item in local.series})
            return replace(catalog, examples=tuple(examples.values()), series=tuple(series.values()))

    def _missing_sources(self, example_id: str | None) -> set[str]:
        """Return release example IDs that have not been acquired for this workspace."""
        if not self._release_sources or not example_id:
            return set()
        selector = example_id.partition(":")[0]
        selected = release_selections(self.release).get(selector, ())
        return set(selected) - set(load_workspace(self.workspace_path)["examples"])

    async def acquire(
        self, example_id: str, emit: Callable[[str], None], *, on_phase: Callable[[str], None] | None = None
    ) -> None:
        """Download missing selected sources before taking the environment operation lock.

        Args:
            example_id: Example or series selector for the operation.
            emit: Callback receiving literal output chunks.
            on_phase: Callback receiving preparation phase descriptions.

        Raises:
            BackendError: A requested example needs native libraries that are unavailable.
        """
        missing = self._missing_sources(example_id)
        if not missing:
            return
        for example in decode_release_catalog(self.release).examples:
            if example.id in missing and not self.capabilities(example):
                raise BackendError(_NATIVE_GUIDANCE)
        if on_phase is None:
            emit(f"Downloading example sources · {example_id}\n")
        await add_examples(
            self.workspace_path, sorted(missing), expected_release=self.release, emit=emit, on_phase=on_phase
        )

    async def validate_action(self, action: str, example_id: str) -> None:
        """Validate the requested action and selection before preparation.

        Args:
            action: Example action to execute.
            example_id: Example or series selector for the operation.
        """
        await self._read_json(self._request("requirements", [example_id], requirements_action=action))

    async def _requirements(self, example_id: str | None) -> dict:
        host = self.platform_tag
        if host not in self.release["platforms"]:
            raise BackendError(
                f"This release does not support {host}; published platforms: {', '.join(self.release['platforms'])}."
            )
        if not example_id:
            raise BackendError("Select an example or series to prepare its wheel dependencies.")
        # A standalone example has one current ID, which an edit to its manifest can change.
        saved = self.state["examples"] if self.state and not self.standalone else ()
        selectors = list(dict.fromkeys([*saved, example_id.partition(":")[0]]))
        requirements = await self._read_json(self._request("requirements", selectors))
        surfaces = {surface for item in requirements["modules"] for surface in item["surfaces"]}
        if self._lacks_native_sdk(surfaces, requirements["system"]):
            raise BackendError(_NATIVE_GUIDANCE)
        return requirements

    def _lacks_native_sdk(self, surfaces: Collection[str], system: Collection[str]) -> bool:
        """Return whether a selection needs native SDKs that neither the user nor the release provides.

        The worker requires a ``native_sdk`` surface for CMake builds and C++ packages, so these two fields suffice.
        """
        return not self.sdk_prefixes and not self._sdk_artifacts() and ("native_sdk" in surfaces or "cpp" in system)

    def _package_extras(self, requirements: dict, surface: str = "python") -> dict[str, tuple[str, ...]]:
        """Return packages and selected extras throughout the requested dependency graph."""
        return resolve_package_extras(requirements["modules"], self.release["packages"], surface)

    def _sdk_artifacts(self) -> dict[str, dict]:
        """Return the published native SDK downloads for this platform."""
        return self.release.get("sdks", {}).get(self.platform_tag, {})

    def _sdk_installed(self, name: str) -> bool:
        return (self.sdk_directory / "share/isaacsim/packages" / name / "package.json").is_file()

    def _sdk_paths(self) -> list[str]:
        """Prefer explicit SDKs, otherwise use the shared prefix of completed downloads for this release."""
        installed = any(map(self._sdk_installed, self._sdk_artifacts()))
        return self.sdk_prefixes or ([str(self.sdk_directory)] if installed else [])

    def _install_sdk(self, name: str, artifact: dict) -> None:
        """Download and validate one SDK before extracting it into the shared prefix.

        Native libraries locate dependency SDK libraries relative to themselves, so all SDKs share one prefix.

        Args:
            name: Native package name.
            artifact: Published download URL and optional checksum.

        Raises:
            BackendError: The SDK URL is not HTTPS or file, or the SDK cannot be downloaded, verified, or installed.
        """  # noqa: DOC501
        url = artifact["url"]
        if urlsplit(url).scheme not in {"https", "file"}:
            raise BackendError("SDK downloads require an HTTPS or file URL.")
        self.sdk_directory.mkdir(parents=True, exist_ok=True)
        try:
            with tempfile.TemporaryDirectory(dir=self.sdk_directory.parent) as temporary:
                archive_path = Path(temporary) / "sdk.tar.xz"
                expected_hash = artifact.get("sha256")
                if "sha256" in artifact and (
                    not isinstance(expected_hash, str) or not re.fullmatch(r"[0-9a-fA-F]{64}", expected_hash)
                ):
                    raise ValueError("Invalid SDK SHA-256 in the release catalog")
                digest = hashlib.sha256()
                with _open_artifact(url) as response, archive_path.open("wb") as stream:
                    downloaded = 0
                    while chunk := response.read(1024**2):
                        downloaded += len(chunk)
                        if downloaded > _SDK_MAX_DOWNLOAD_BYTES:
                            raise ValueError("SDK download exceeds its size limit")
                        digest.update(chunk)
                        stream.write(chunk)
                if expected_hash is not None and digest.hexdigest() != expected_hash.lower():
                    raise ValueError("SDK checksum mismatch")
                with _open_sdk_archive(archive_path) as archive:
                    members, package = _validate_sdk_archive(archive, self.sdk_directory, name, self.version)
                    archive.extractall(self.sdk_directory, members, filter="data")
                    # Extract the manifest last so an interrupted extraction never looks installed.
                    archive.extract(package, self.sdk_directory, filter="data")
        except (OSError, ValueError, EOFError, KeyError, lzma.LZMAError, tarfile.TarError) as error:
            raise BackendError(f"Cannot install native SDK {name} from {url}: {error}") from error

    async def _prepare_sdks(self, requirements: dict, emit: Callable[[str], None]) -> None:
        """Acquire the selected native packages and their transitive SDK dependencies.

        Args:
            requirements: Combined workspace requirements.
            emit: Destination for progress messages.

        Raises:
            BackendError: The selection needs native SDK downloads for a release other than the local wheels version,
                or the workspace's saved catalog has no SDK download for a package.
        """
        if self.sdk_prefixes:
            return
        artifacts = self._sdk_artifacts()
        packages = self._package_extras(requirements, "native_sdk")
        # Downloads pair release SDKs with the wheels, so only a selection that downloads one needs matching versions.
        if packages and artifacts and self.version != self.release["version"]:
            raise BackendError(
                f"Native SDK downloads match release {self.release['version']}, not wheels version {self.version}. "
                "Set CMAKE_PREFIX_PATH to SDKs that match the wheels."
            )
        for package in packages:
            name = package.replace("-", "_")
            if name not in artifacts:
                raise BackendError(f"No native SDK download for {name} in this workspace's saved catalog.")
            if not self._sdk_installed(name):
                emit(f"Downloading native SDK · {name}\n")
                install = asyncio.create_task(asyncio.to_thread(self._install_sdk, name, artifacts[name]))
                try:
                    await asyncio.shield(install)
                except asyncio.CancelledError:
                    # Keep the workspace lock until the download thread stops writing to the SDK cache.
                    cleanup = asyncio.gather(install, return_exceptions=True)
                    while not cleanup.done():
                        try:
                            await asyncio.shield(cleanup)
                        except asyncio.CancelledError:
                            pass
                    raise

    async def _validate(
        self, requirements: dict, package_extras: dict[str, tuple[str, ...]], emit: Callable[[str], None]
    ) -> int:
        payload = [
            self.version,
            self.usd_variant,
            package_extras,
            requirements["python_packages"],
            {
                name: item["version"]
                for name, item in requirements.get("python_override_state", {}).items()
                if "@" in item["requirement"]
            },
            self.allow_incompatible,
        ]
        try:
            return await asyncio.wait_for(
                self._stream_command([self.python, "-I", "-c", _PROBE, json.dumps(payload)], emit),
                _VALIDATE_TIMEOUT_SECONDS,
            )
        except asyncio.TimeoutError as error:
            raise BackendError("Published wheel validation timed out; run preparation again.") from error

    async def check_ready(self, example_id: str | None = None) -> Readiness:
        """Check saved dependencies, required SDKs, and runnable examples.

        Args:
            example_id: Example or series selector, or None for shared prerequisites.

        Returns:
            Prerequisite status and runnable example IDs.
        """
        with self.operation():
            instructions, output = "Build to prepare this selection's published wheels.", []
            missing = self._missing_sources(example_id)
            if missing:
                if any(
                    not self.capabilities(example)
                    for example in decode_release_catalog(self.release).examples
                    if example.id in missing
                ):
                    return Readiness(False, _NATIVE_GUIDANCE)
                return Readiness(
                    False,
                    "Example sources will download automatically",
                    "Build, Run, or Test downloads this selection and prepares its dependencies.",
                    can_prepare=True,
                )
            try:
                requirements = await self._requirements(example_id)
                if not self.sdk_prefixes and any(
                    not self._sdk_installed(name.replace("-", "_"))
                    for name in self._package_extras(requirements, "native_sdk")
                ):
                    return Readiness(False, "Native SDKs need preparation", instructions, can_prepare=True)
                package_extras = self._package_extras(requirements)
            except BackendError as error:
                return Readiness(False, str(error), instructions, can_prepare=example_id is None)
            if self.state is None or not self.state["ready"]:
                return Readiness(False, "Published wheels need preparation", instructions, can_prepare=True)
            expected_extras = _state_extras(package_extras)
            if self.state["package_extras"] != expected_extras:
                return Readiness(False, "Library extras changed; prepare this selection", can_prepare=True)
            if self.state["wheels"] != self._wheel_fingerprint():
                return Readiness(False, "Local wheels changed; prepare this selection", can_prepare=True)
            if self.state["sdk_prefixes"] != self._sdk_paths():
                return Readiness(False, "Local SDK paths changed; rebuild this selection", can_prepare=True)
            if (
                self.state["python_overrides"] != requirements.get("python_override_state", {})
                or self.state["allow_incompatible_dependencies"] != self.allow_incompatible
            ):
                return Readiness(False, "Python dependency overrides changed; prepare this selection", can_prepare=True)
            try:
                code = (
                    0
                    if self._validated == requirements
                    else await self._validate(requirements, package_extras, output.append)
                )
            except BackendError as error:
                return Readiness(False, str(error), instructions, can_prepare=True, validation_failed=True)
            if code:
                return Readiness(
                    False,
                    "Published wheel validation failed",
                    instructions,
                    "".join(output)[-8000:],
                    can_prepare=True,
                    validation_failed=True,
                )
            self._validated = requirements
            document = await self._read_json(self._request("check", [example_id.partition(":")[0]]))
            return Readiness(True, "Published wheels ready", runnable_examples=frozenset(document["runnable_examples"]))

    def _pip(self, *arguments: str) -> list[str]:
        return [self.python, "-I", "-m", "pip", "--isolated", "--disable-pip-version-check", *arguments]

    async def prepare(
        self,
        emit: Callable[[str], None],
        example_id: str | None = None,
        *,
        on_phase: Callable[[str], None] | None = None,
    ) -> int:
        """Update the union in place, reporting optional phase labels separately from raw output.

        Refresh the saved version when local library wheels change versions.
        Failures leave the environment explicitly unready. The caller must acquire the
        SDK sources first.

        Args:
            emit: Callback receiving literal output chunks.
            example_id: Example or series selector, or None for shared prerequisites.
            on_phase: Callback receiving preparation phase descriptions.

        Returns:
            Preparation exit code.

        Raises:
            BackendError: The interpreter for local wheels is not the supported Python version, or the wheel directory, wheel index or
                native SDK downloads cannot supply the selected libraries.
        """
        with self.operation():
            if self.wheels and (version := local_wheels_version(self.wheels, self.release)) != self.version:
                manifest = load_workspace(self.workspace_path)
                manifest["version"] = version
                write_json(self.workspace_path / "workspace.json", manifest)
                self.version = version
                self.label = f"Workspace · {self.workspace_path} · {version} · {self.usd_variant}"
                if manifest.get("source"):
                    self.label += f" · local · {self.root} (unverified pairing)"
            if self.state and (await self.check_ready(example_id)).ready:
                self._activate({**self.state, "examples": self._validated["examples"]})
                self._remove_abandoned_environments()
                return 0
            requirements = await self._requirements(example_id)
            package_extras = self._package_extras(requirements)
            constraints = []
            supported: tuple[Tag, ...] = ()
            if self.wheels:
                python_version, supported = await interpreter_tags(
                    self.bootstrap_python, root=self.root, environment=self._environment()
                )
                if python_version != RUNNER_PYTHON:
                    raise BackendError(f"Published wheels require Python {PYTHON_VERSION}")
            for name in package_extras:
                variant = self.usd_variant if self.release["packages"][name]["variants"] else ""
                if self.wheels:
                    wheel = local_wheel(self.wheels, name, self.version, variant, supported)
                    constraints.append(f"{name} @ {wheel.as_uri()}")
                elif variant:
                    url = await asyncio.to_thread(_schema_url, self.index_url, name, self.version, self.usd_variant)
                    constraints.append(f"{name} @ {url}")
                else:
                    constraints.append(f"{name}==={self.version}")
            self.storage.mkdir(parents=True, exist_ok=True)
            self._validated = None
            self._activate(
                {
                    "schema_version": 1,
                    "environment": self.state["environment"] if self.state else uuid.uuid4().hex,
                    "ready": False,
                    "examples": requirements["examples"],
                    "sdk_prefixes": self._sdk_paths(),
                    "python_overrides": requirements.get("python_override_state", {}),
                    "package_extras": _state_extras(package_extras),
                    "allow_incompatible_dependencies": self.allow_incompatible,
                    "wheels": self._wheel_fingerprint(),
                }
            )
            await self._prepare_sdks(requirements, emit)
            self.environment.mkdir(parents=True, exist_ok=True)
            # A reused CMake cache can retain paths into replaced wheels or SDKs.
            if self.build_root.exists():
                shutil.rmtree(self.build_root)
            indexes = [
                f"--index-url={self.index_url}",
                *(f"--extra-index-url={url}" for url in self.release.get("extra_index_urls", [])),
                *([f"--find-links={self.wheels}"] if self.wheels else []),
            ]
            python_packages = requirements["baseline_python_packages" if self.allow_incompatible else "python_packages"]
            overrides = [
                item["requirement"]
                for item in requirements.get("python_override_state", {}).values()
                if self.allow_incompatible or "@" in item["requirement"]
            ]

            async def stream(command: list[str]) -> int:
                return await self._stream_command(command, emit)

            async def install() -> int:
                constraint_path = self.environment / "constraints.txt"
                constraint_path.write_text("\n".join(constraints) + "\n")
                return await stream(
                    self._pip(
                        "install",
                        *indexes,
                        f"--only-binary={','.join(package_extras) or ':none:'}",
                        f"--constraint={constraint_path}",
                        "packaging>=23.2",
                        *(
                            name + ("[" + ",".join(extras) + "]" if extras else "")
                            for name, extras in package_extras.items()
                        ),
                        *python_packages,
                    )
                )

            async def check_compatibility() -> int:
                code = await stream(self._pip("check"))
                if code and self.allow_incompatible and code == 1:
                    emit("Continuing despite dependency conflicts (--allow-incompatible-dependencies).\n")
                    return 0
                return code

            create_environment = [
                self.bootstrap_python,
                "-I",
                "-c",
                "import sys, venv; "
                f"sys.version_info[:2] == {RUNNER_PYTHON} or "
                f"sys.exit('Published wheels require Python {PYTHON_VERSION}'); "
                "import ensurepip, importlib.metadata, sysconfig; "
                "site = sysconfig.get_path('purelib', scheme='venv', "
                "vars={'base': sys.argv[1], 'platbase': sys.argv[1]}); "
                "pip_version = next((d.version for d in importlib.metadata.distributions(path=[site], name='pip')), None); "
                "venv.create(sys.argv[1], with_pip=pip_version != ensurepip.version())",
                str(self.environment / "venv"),
            ]
            reinstalled = [*(constraints if self.wheels else []), *overrides]
            reinstall = self._pip("install", *indexes, "--no-deps", "--force-reinstall", *reinstalled)
            steps = [
                ("Preparing Python environment", lambda: stream(create_environment)),
                ("Installing Python dependencies", install),
                # Reinstall local wheels and named overrides even for a rebuild with the same version.
                *([("Reinstalling local wheels and overrides", lambda: stream(reinstall))] if reinstalled else []),
                ("Checking dependency compatibility", check_compatibility),
                ("Validating installed libraries", lambda: self._validate(requirements, package_extras, emit)),
                (
                    "Building examples",
                    lambda: self._stream_request(self._request("build", requirements["examples"]), emit),
                ),
            ]
            for phase, step in steps:
                if on_phase is not None:
                    on_phase(phase)
                if code := await step():
                    return code
            self._activate({**self.state, "ready": True, "sdk_prefixes": self._sdk_paths()})
            self._validated = requirements
            self._remove_abandoned_environments()
            return 0

    async def execute(self, action: str, example_id: str, emit: Callable[[str], None]) -> int:
        """Execute a build or test using the prepared workspace environment.

        Args:
            action: Example action to execute.
            example_id: Example or series selector for the operation.
            emit: Callback receiving literal output chunks.

        Returns:
            Exit code from the selected action.
        """
        with self.operation():
            await self._require_ready(example_id)
            return await super().execute(action, example_id, emit)

    async def run(self, example_id: str, arguments: tuple[str, ...], emit: Callable[[str], None]) -> int:
        """Run the selected example in its prepared workspace environment.

        Args:
            example_id: Example or series selector for the operation.
            arguments: Literal arguments forwarded to the selected command.
            emit: Callback receiving literal output chunks.

        Returns:
            Example process exit code.
        """
        with self.operation():
            await self._require_ready(example_id)
            return await super().run(example_id, arguments, emit)

    async def _require_ready(self, example_id: str) -> None:
        readiness = await self.check_ready(example_id)
        if not readiness.ready:
            raise BackendError(f"{readiness.message}. {readiness.instructions}")
        self._activate({**self.state, "examples": self._validated["examples"]})
