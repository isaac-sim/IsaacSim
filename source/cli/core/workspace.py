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

"""Workspace layout, locking, and creation from release or development sources."""

from __future__ import annotations

import contextlib
import json
import os
import shutil
import stat
import tempfile
from collections.abc import Callable, Iterator
from pathlib import Path

from isaacsim_cli.core.contract import SYSTEM_REQUIREMENTS
from isaacsim_cli.core.gitsource import fetch_git
from isaacsim_cli.core.models import BackendError
from isaacsim_cli.core.process import staging_directory
from isaacsim_cli.core.release import load_release, release_selections, validate_release
from packaging.version import InvalidVersion, Version


@contextlib.contextmanager
def workspace_lock(root: Path) -> Iterator[None]:
    """Hold an advisory lock until the owning file descriptor closes.

    Args:
        root: Checkout or workspace root.

    Yields:
        None while the workspace operation lock is held.

    Raises:
        BackendError: The workspace cannot be locked or is busy.
    """
    root = root.expanduser().resolve()
    try:
        root.parent.mkdir(parents=True, exist_ok=True)
        # Retain the inode so concurrent openers always lock the same file.
        stream = (root.parent / f".{root.name}.isaacsim.lock").open("a+b")
    except OSError as error:
        raise BackendError(f"Cannot lock workspace {root}: {error}") from error
    with stream:
        try:
            if os.name == "nt":
                import msvcrt

                if stream.tell() == 0:
                    stream.write(b"\0")
                    stream.flush()
                stream.seek(0)
                msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl

                fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as error:
            raise BackendError(f"Workspace is busy: {root}") from error
        yield


def write_json(path: Path, document: dict) -> None:
    """Replace state atomically using a temporary file on the same filesystem.

    Args:
        path: Path to read or update.
        document: Decoded document to validate.
    """
    with tempfile.TemporaryDirectory(dir=path.parent) as temporary:
        candidate = Path(temporary) / path.name
        candidate.write_text(json.dumps(document, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        candidate.replace(path)


def _read_json(path: Path, *, schema_version: int = 1) -> dict:
    try:
        if not stat.S_ISREG(path.stat().st_mode):
            raise ValueError("Expected a regular file")
        document = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(document, dict) or document.get("schema_version") != schema_version:
            raise ValueError("Unsupported schema version")
        return document
    except (OSError, RecursionError, ValueError) as error:
        raise BackendError(f"Cannot read {path}: {error}") from error


def load_workspace(root: Path) -> dict:
    """Read saved workspace identity without fetching or installing anything.

    Args:
        root: Checkout or workspace root.

    Returns:
        Saved workspace identity and source selection.

    Raises:
        BackendError: The workspace metadata is unreadable or has an invalid source or example list.
    """
    marker = root / "workspace.json"
    if marker.is_symlink():
        raise BackendError(f"Workspace metadata must be a regular file: {marker}")
    document = _read_json(marker)
    source = document.get("source")
    if source is not None and (not isinstance(source, dict) or source.get("kind") != "local"):
        raise BackendError("Only local example sources are supported in workspace.json. Create a new workspace.")
    if source is None:
        examples = document.get("examples")
        if not isinstance(examples, list) or not all(isinstance(item, str) for item in examples):
            raise BackendError("Invalid workspace.json: expected a list of example IDs.")
    return document


def load_saved_release(root: Path) -> dict:
    """Return the release catalog stored with the workspace.

    Args:
        root: Checkout or workspace root.

    Returns:
        Validated saved release catalog.

    Raises:
        BackendError: The saved release is invalid.
    """
    try:
        document = _read_json(root / "release.json", schema_version=3)
        return validate_release(document)
    except BackendError as error:
        if isinstance(error.__cause__, OSError):
            raise
        raise BackendError(f"{error} Create a new workspace from a current release.") from error


def _merge_sources(stage: Path, destination: Path, manifest: dict) -> None:
    """Install validated additions and undo every new file if saving the manifest fails.

    Args:
        stage: Directory containing validated additions.
        destination: Workspace destination directory.
        manifest: Workspace identity and acquired example inventory.

    Raises:
        BackendError: A destination contains a symlink or conflicting modified file.
    """
    additions = []
    for source in sorted(path for path in stage.rglob("*") if path.is_file()):
        target = destination / source.relative_to(stage)
        if any(parent.is_symlink() for parent in (target, *target.parents)):
            raise BackendError(f"Workspace contains a symlink: {target}")
        if target.exists():
            if not target.is_file() or target.read_bytes() != source.read_bytes():
                raise BackendError(f"Preserving modified or conflicting file: {target}")
        else:
            additions.append((source, target))
    with contextlib.ExitStack() as rollback:
        for source, target in additions:
            for directory in reversed((target.parent, *target.parent.parents)):
                if not directory.exists():
                    directory.mkdir()
                    rollback.callback(directory.rmdir)
            rollback.callback(target.unlink, missing_ok=True)
            shutil.copy2(source, target)
        write_json(destination / "workspace.json", manifest)
        rollback.pop_all()


_BUILT_WHEELS = "_build/isaacsim-libraries-artifacts/release"
_NEW_DIRECTORY = "Choose a new or empty workspace directory. Refresh uses a new workspace."


def check_destination(destination: Path, *, allow_nonempty: bool) -> bool:
    """Reject unsafe workspace destinations; creating callers hold the workspace lock.

    Args:
        destination: Workspace destination directory.
        allow_nonempty: Whether to preserve existing files while initializing the workspace.

    Returns:
        Whether the destination already holds a workspace.

    Raises:
        BackendError: The destination is not usable, has existing workspace state, or is not empty when that is not
            allowed.
    """
    marker = destination / "workspace.json"
    if marker.is_symlink() or (marker.exists() and not marker.is_file()):
        raise BackendError(f"Workspace metadata must be a regular file: {marker}")
    existing = marker.is_file()
    if destination.exists() and not destination.is_dir():
        raise BackendError("Choose a workspace directory.")
    if existing:
        return True
    for name in ("release.json", ".isaacsim"):
        reserved = destination / name
        if reserved.exists() or reserved.is_symlink():
            raise BackendError(f"Preserving existing workspace state: {reserved}")
    if not allow_nonempty and destination.exists() and any(destination.iterdir()):
        raise BackendError(_NEW_DIRECTORY)
    return False


def _new_manifest(url: str | None, release: dict) -> dict:
    """Describe a workspace with no examples yet."""
    return {
        "schema_version": 1,
        "release_url": url,
        "version": release["version"],
        "usd_variant": release["usd_variants"][0],
        "config": "Release",
        "examples": [],
    }


def _commit(stage: Path, destination: Path, manifest: dict) -> None:
    """Move a staged workspace into place or merge it into an existing directory.

    Args:
        stage: Directory containing the validated workspace files.
        destination: Workspace destination directory.
        manifest: Workspace identity and acquired example inventory.

    Raises:
        BackendError: The workspace cannot be saved.
    """
    try:
        if destination.exists():
            _merge_sources(stage, destination, manifest)
        else:
            write_json(stage / "workspace.json", manifest)
            stage.rename(destination)
    except OSError as error:
        raise BackendError(f"Cannot save workspace: {error}") from error


def local_wheels_version(wheels: Path, release: dict) -> str:
    """Return the single library version of the release packages built in a directory.

    Args:
        wheels: Directory containing locally built library wheels.
        release: Validated release catalog naming the library packages.

    Returns:
        Version shared by the release package wheels.

    Raises:
        BackendError: The directory does not contain exactly one valid version of the release package wheels.
    """
    names = {name.replace("-", "_") for name in release["packages"]}
    versions = {path.name.split("-")[1] for path in wheels.glob("*.whl") if path.name.split("-")[0] in names}
    if len(versions) != 1:
        raise BackendError(f"Expected library wheels of one version in {wheels}; found {sorted(versions) or 'none'}.")
    version = versions.pop()
    try:
        Version(version)
    except InvalidVersion as error:
        raise BackendError(f"Invalid library wheel version in {wheels}: {version!r}") from error
    return version


def check_collection_destination(requested: Path, resolved: Path) -> None:
    """Keep workspace state outside managed collections, including through aliases.

    Args:
        requested: Workspace path after home expansion, before resolving links.
        resolved: Resolved workspace path.

    Raises:
        BackendError: Either path is in a managed collection.
    """
    collections = ("source/examples", "source/benchmarks", "source/applications/apps")
    for path in {Path(os.path.abspath(requested)), resolved}:
        for parent in path.parents:
            if any(path.is_relative_to(parent / collection) for collection in collections) and (
                (parent / SYSTEM_REQUIREMENTS).is_file() or (parent / "workspace.json").is_file()
            ):
                raise BackendError(
                    "Keep workspace state outside managed source collections. Select an external --workspace."
                )


async def init_development_workspace(
    destination: Path,
    *,
    source_root: Path,
    wheels: Path | None = None,
    release_url: str | None = None,
    allow_nonempty: bool = False,
    standalone: bool = False,
    emit: Callable[[str], None] = lambda text: None,
) -> dict:
    """Create a workspace over a live local checkout or example.

    Args:
        destination: Workspace destination directory.
        source_root: Live source checkout or example directory.
        wheels: Locally built library wheels, or None for the checkout's Release build if present.
        release_url: Catalog URL, or None to read the bundled catalog.
        allow_nonempty: Whether to preserve existing files while initializing the workspace.
        standalone: Whether the caller explicitly selected a single example to run.
        emit: Callback receiving literal output chunks.

    Returns:
        Saved workspace identity and source path.

    Raises:
        BackendError: The source selection is invalid, the destination is inside the example sources, or the
            destination is not empty.
    """
    requested = destination.expanduser()
    destination = requested.resolve()
    source_root = source_root.expanduser().resolve()
    checkout = (source_root / SYSTEM_REQUIREMENTS).is_file() and (source_root / "source/examples").is_dir()
    standalone = standalone or not checkout
    if standalone and not (source_root / "isaacsim.toml").is_file():
        raise BackendError(
            "Select a source root containing source/examples and shared system requirements, "
            "or an example directory containing isaacsim.toml."
        )
    if wheels is None and not standalone and (built := source_root / _BUILT_WHEELS).is_dir():
        wheels = built
    check_collection_destination(requested, destination)
    with workspace_lock(destination):
        if check_destination(destination, allow_nonempty=allow_nonempty):
            raise BackendError(_NEW_DIRECTORY)
        release = await load_release(release_url)
        manifest = _new_manifest(release_url, release)
        manifest["source"] = {"kind": "local", "path": str(source_root)}
        if standalone:
            manifest["source"]["standalone"] = True
        if wheels is not None:
            wheels = wheels.expanduser().resolve()
            manifest["wheels"] = str(wheels)
            manifest["version"] = local_wheels_version(wheels, release)
        with staging_directory(".isaacsim-source-", destination.parent) as temporary:
            stage = Path(temporary) / "workspace"
            stage.mkdir()
            write_json(stage / "release.json", release)
            _commit(stage, destination, manifest)
        emit(f"Workspace ready: {destination}\nSource: {source_root}\n")
        if wheels is not None:
            emit(f"Wheels: {wheels} ({manifest['version']})\n")
        return manifest


def _select_examples(release: dict, selectors: list[str], all_examples: bool) -> tuple[dict, set[str]]:
    """Expand example and series IDs into example IDs.

    Args:
        release: Validated release catalog.
        selectors: Example or series IDs.
        all_examples: Whether to select every published example.

    Returns:
        Catalog examples by ID and the selected example IDs.

    Raises:
        BackendError: A selector names an unknown example or series.
    """
    examples = {item["id"]: item for item in release["examples"]}
    choices = release_selections(release)
    try:
        selected = set(examples) if all_examples else {item for selector in selectors for item in choices[selector]}
    except KeyError as error:
        raise BackendError(f"Unknown example or series: {error.args[0]}") from error
    return examples, selected


async def add_examples(
    destination: Path,
    selectors: list[str],
    *,
    release_url: str | None = None,
    all_examples: bool = False,
    expected_release: dict | None = None,
    allow_nonempty: bool = False,
    emit: Callable[[str], None] = lambda text: None,
    on_phase: Callable[[str], None] | None = None,
) -> dict:
    """Create a release workspace or add published examples to one, preserving edits.

    Args:
        destination: Workspace destination directory.
        selectors: Example or series IDs; an empty list only creates the workspace.
        release_url: Catalog URL, or None to reuse a saved release or read the bundled catalog.
        all_examples: Whether to acquire every published example.
        expected_release: Catalog that must match the workspace release.
        allow_nonempty: Whether to preserve existing files while initializing the workspace.
        emit: Callback receiving literal output chunks.
        on_phase: Callback receiving preparation phase descriptions.

    Returns:
        Saved workspace identity and acquired example IDs.

    Raises:
        BackendError: The selection or saved example list is invalid, the workspace uses development sources, or it
            belongs to a different release or repository.
    """
    if all_examples and selectors:
        raise BackendError("Choose example or series IDs, or all examples.")
    destination = destination.expanduser().resolve()
    with workspace_lock(destination):
        existing = check_destination(destination, allow_nonempty=allow_nonempty)
        saved_release = load_saved_release(destination) if existing else None
        release = (
            saved_release if saved_release is not None and release_url is None else await load_release(release_url)
        )
        if expected_release is not None and release != expected_release:
            raise BackendError("The release changed after selection. Reload the catalog before downloading.")
        if existing:
            manifest = load_workspace(destination)
            if "source" in manifest:
                raise BackendError("This workspace uses development sources; add or edit examples in its source tree.")
            if saved_release != release:
                raise BackendError("This workspace belongs to a different release. Choose a new directory.")
        else:
            manifest = _new_manifest(release_url, release)
        examples, selected = _select_examples(release, selectors, all_examples)
        acquired = set(manifest["examples"])
        if not acquired <= examples.keys():
            raise BackendError("Invalid workspace.json: unknown example IDs for the saved release.")
        new_ids = selected - acquired
        if existing and not new_ids:
            if selected:
                emit("Selected examples are already downloaded.\n")
            return manifest
        selected_files = set()
        if new_ids:
            selected_files = set(release["common_files"]).union(*(examples[key]["files"] for key in new_ids))
        if existing and manifest["examples"]:
            # Already acquired files belong to the user, including shared helpers.
            selected_files.difference_update(
                release["common_files"], *(examples[key]["files"] for key in manifest["examples"])
            )
        manifest.setdefault("repository", release["repository"])
        manifest["examples"] = sorted(acquired | selected)
        with staging_directory(".isaacsim-source-", destination.parent) as temporary:
            stage = Path(temporary) / "workspace"
            stage.mkdir()
            if selected_files:
                checkout = Path(temporary) / "checkout"
                if on_phase is not None:
                    on_phase("Fetching example sources")
                await fetch_git(
                    manifest["repository"], release["source_revision"], checkout, emit, paths=sorted(selected_files)
                )
                for relative in sorted(selected_files):
                    target = stage / relative
                    target.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(checkout / relative, target)
            if not existing:
                write_json(stage / "release.json", release)
            _commit(stage, destination, manifest)
        emit(f"Workspace ready: {destination}\n")
        return manifest
