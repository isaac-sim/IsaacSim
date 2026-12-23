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

"""Pinned, partial Git source acquisition."""

from __future__ import annotations

import os
import re
from collections.abc import Callable
from pathlib import Path, PurePosixPath
from urllib.parse import urlsplit

from isaacsim_cli.core.contract import LFS_POINTER
from isaacsim_cli.core.models import BackendError
from isaacsim_cli.core.process import start_process, stream_process

COMMIT_HASH = re.compile(r"[0-9a-f]{40}|[0-9a-f]{64}")


def validate_repository(repository: str) -> str:
    """Accept ordinary Git transports and local repositories without embedded secrets.

    Args:
        repository: Git repository URL or local path.

    Returns:
        Validated repository URL or resolved local path.

    Raises:
        BackendError: The repository is empty, malformed, unsupported, carries credentials, query, or fragment, or
            lacks a host or cannot be resolved.
    """
    if not isinstance(repository, str) or not repository.strip() or any(c in repository for c in "\r\n\0"):
        raise BackendError("Specify a Git repository URL or local repository path.")
    if repository.startswith("-") or re.match(r"^[a-zA-Z][a-zA-Z0-9+.-]*::", repository):
        raise BackendError("Unsupported Git repository URL.")
    try:
        local = Path(repository).expanduser()
        if local.is_absolute() or local.exists():
            return str(local.resolve())
    except (OSError, RuntimeError, ValueError) as error:
        # The original input may be an unvalidated URL containing credentials.
        raise BackendError("Cannot resolve the repository path.") from error
    try:
        parsed = urlsplit(repository)
    except ValueError as error:
        raise BackendError("Specify a valid Git repository URL.") from error
    if parsed.scheme in {"https", "ssh", "file"}:
        if parsed.password or (parsed.scheme == "https" and parsed.username):
            raise BackendError("Use a Git repository URL without embedded credentials.")
        if parsed.query or parsed.fragment:
            raise BackendError("Specify the repository URL without a query or fragment.")
        if parsed.scheme != "file" and not parsed.hostname:
            raise BackendError("Specify a complete Git repository URL.")
        return repository
    if "://" not in repository and re.fullmatch(r"(?:[\w.-]+@)?[\w.-]+:[^\s:]+", repository):
        return repository
    raise BackendError("Use an HTTPS, SSH, or file repository URL, or a local repository path.")


async def _run_git(root: Path, arguments: list[str], emit: Callable[[str], None]) -> str:
    """Run Git with streamed output and reap its process tree when interrupted.

    Args:
        root: Checkout or workspace root.
        arguments: Literal arguments forwarded to the selected command.
        emit: Callback receiving literal output chunks.

    Returns:
        Combined Git command output.

    Raises:
        BackendError: Git exits with a nonzero status or the server does not support partial fetches.
    """
    excluded = set(
        "GIT_DIR GIT_WORK_TREE GIT_INDEX_FILE GIT_OBJECT_DIRECTORY GIT_ALTERNATE_OBJECT_DIRECTORIES "
        "GIT_COMMON_DIR GIT_NAMESPACE".split()
    )
    environment = {key: value for key, value in os.environ.items() if key not in excluded}
    environment.update(GIT_TERMINAL_PROMPT="0", GIT_LFS_SKIP_SMUDGE="1", LC_ALL="C")
    settings = {
        "core.hooksPath": str(root / ".git/disabled-hooks"),
        "filter.lfs.process": "",
        "filter.lfs.smudge": "",
        "filter.lfs.required": "false",
        "submodule.recurse": "false",
    }
    command = ["git", *(arg for key, value in settings.items() for arg in ("-c", f"{key}={value}")), *arguments]
    process = await start_process(command, root, environment)
    output = ""

    def capture(text: str) -> None:
        nonlocal output
        combined = output + text
        emit(text)
        if "filtering not recognized by server, ignoring" in combined:
            raise BackendError("The Git server does not support partial fetches. Use a local checkout.")
        output = combined[-8000:]

    code = await stream_process(process, capture)
    if code:
        raise BackendError(output.strip() or f"Git {arguments[0]} failed with exit code {code}.")
    return output.strip()


def _validate_tree(root: Path, paths: list[str]) -> None:
    """Reject redirected files and assets that were not hydrated before acquisition.

    Args:
        root: Checkout or workspace root.
        paths: Source paths to acquire or validate.

    Raises:
        BackendError: A source path is missing, contains a symlink, or holds a Git LFS pointer.
    """
    for relative in paths:
        path = root / relative
        if any(item.is_symlink() for item in (path, *(root / parent for parent in Path(relative).parents))):
            raise BackendError(f"Git example sources must not contain symlinks: {relative}")
        if not path.is_file():
            raise BackendError(f"The catalog commit has no file {relative}.")
        with path.open("rb") as stream:
            if stream.read(200).startswith(LFS_POINTER):
                raise BackendError(
                    f"Unresolved Git LFS asset: {relative}. Use a local checkout with its LFS assets already hydrated."
                )


async def fetch_git(
    repository: str,
    commit: str,
    destination: Path,
    emit: Callable[[str], None] = lambda text: None,
    *,
    paths: list[str],
) -> None:
    """Fetch catalog files at a pinned commit into a new directory.

    Args:
        repository: Git repository URL or local path.
        commit: Full commit hash from the catalog.
        destination: New checkout directory.
        emit: Callback receiving literal output chunks.
        paths: Catalog file paths to acquire.

    Raises:
        BackendError: The commit is invalid, the fetched revision does not match the catalog, or a source path is
            unsafe or missing.
    """
    repository = validate_repository(repository)
    if not COMMIT_HASH.fullmatch(commit):
        raise BackendError("The catalog source revision must be a full commit hash.")
    for relative in paths:
        path = PurePosixPath(relative)
        if (
            not path.parts
            or path.parts[0] not in ("source", "LICENSE")
            or any(part in ("..", ".git") for part in path.parts)
            or path.as_posix() != relative
            or any(c in relative for c in "\\:\r\n\0")
        ):
            raise BackendError(f"Unsafe source path: {relative}")
    destination.mkdir(parents=True)
    await _run_git(destination, ["init", "--quiet", "--template="], emit)
    await _run_git(destination, ["remote", "add", "origin", repository], emit)
    await _run_git(destination, ["config", "remote.origin.promisor", "true"], emit)
    await _run_git(destination, ["config", "remote.origin.partialclonefilter", "blob:none"], emit)
    await _run_git(destination, ["sparse-checkout", "init", "--no-cone"], emit)
    # Write literal patterns directly: no shell expansion or command-line length limit.
    (destination / ".git/info/sparse-checkout").write_text(
        "".join("/" + re.sub(r"([*?\[\] !#])", r"\\\1", path) + "\n" for path in paths), encoding="utf-8"
    )
    emit(f"Fetching examples from {repository} at {commit}\n")
    await _run_git(
        destination,
        ["fetch", "--no-tags", "--no-recurse-submodules", "--depth=1", "--filter=blob:none", "origin", commit],
        emit,
    )
    if await _run_git(destination, ["rev-parse", "--verify", "FETCH_HEAD^{commit}"], lambda text: None) != commit:
        raise BackendError("The fetched commit does not match the catalog.")
    await _run_git(destination, ["checkout", "--quiet", "--detach", commit], emit)
    _validate_tree(destination, paths)
