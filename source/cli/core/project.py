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

"""Write a new Isaac Sim project that depends on a chosen set of libraries.

This module never imports Textual; `isaacsim-cli create` runs in a minimal installation.
"""

from __future__ import annotations

import os
import re
import shlex
import shutil
import sys
from collections.abc import Callable, Collection, Iterable, Mapping
from pathlib import Path

from isaacsim_cli.core.backend import find_checkout_root
from isaacsim_cli.core.contract import (
    GENERATED_DIRECTORY_NAMES,
    GENERATED_FILE_NAMES,
    GENERATED_FILE_SUFFIXES,
    NAME_PATTERN,
    SYSTEM_REQUIREMENTS,
)
from isaacsim_cli.core.gitsource import fetch_git
from isaacsim_cli.core.models import BackendError
from isaacsim_cli.core.process import staging_directory
from isaacsim_cli.core.selection import Resolution, resolve
from isaacsim_cli.core.wheels import WheelBackend, host_platform
from isaacsim_cli.core.workspace import load_workspace

PROJECTS = "source/examples/libraries/projects"

HELLO_WORLD = "source/examples/libraries/isaacsim_common/logging/hello_world"


def release_ids(release: Mapping) -> set[str]:
    """Return the example and series IDs of a release catalog.

    Args:
        release: Release catalog document.

    Returns:
        IDs a new project must not reuse.
    """
    return {item["id"] for item in (*release["examples"], *release["series"])}


def validate_name(name: str, taken: Collection[str] = ()) -> str:
    """Check that a project name is a safe directory name and a valid example ID.

    Args:
        name: Requested project name.
        taken: Example and series IDs that the name must not reuse.

    Returns:
        The validated name.

    Raises:
        BackendError: The name is invalid or already an example or series ID.
    """
    if not NAME_PATTERN.fullmatch(name) or name in GENERATED_DIRECTORY_NAMES:
        raise BackendError(
            f"Invalid project name {name!r}: use lowercase letters, digits, and underscores, starting with a letter; "
            "build and dist are reserved."
        )
    if name in taken:
        raise BackendError(f"The name {name!r} is already an example or series ID in this release.")
    return name


def command_line(name: str, template: str, libraries: Iterable[str]) -> str:
    """Return the `create` command that repeats a selection.

    Args:
        name: Project name.
        template: Template type.
        libraries: Explicitly chosen library IDs.

    Returns:
        Shell command text.
    """
    return f"isaacsim-cli create {name} --template {template} --libs {' '.join(libraries)}"


def native_sdks(release: Mapping) -> Collection[str]:
    """Return the libraries that publish a native SDK for this host.

    Args:
        release: Release catalog document.

    Returns:
        Library IDs with an SDK download.
    """
    return release["sdks"].get(host_platform(), {})


def template_errors(template: str, libraries: Iterable[str], release: Mapping) -> list[str]:
    """Return why a template cannot use the chosen libraries.

    Args:
        template: Project template.
        libraries: Explicitly chosen library IDs.
        release: Release catalog document.

    Returns:
        One message naming libraries without a native SDK, or none.
    """
    if template == "python":
        return []
    missing = ", ".join(library for library in libraries if library not in native_sdks(release))
    return [f"The {template} template needs native SDKs, which these libraries lack: {missing}."] if missing else []


def _write_template(target: Path, name: str, template: str, libraries: list[str]) -> None:
    """Copy a hello_world template, rename it to the project, and list the libraries in its manifest."""
    package = Path(__file__).resolve().parents[1]
    checkout = find_checkout_root(package)
    source = checkout / HELLO_WORLD if checkout else package / "_templates"
    shutil.copytree(source / template, target, ignore=shutil.ignore_patterns("__pycache__"))
    for path in target.iterdir():
        path.write_text(path.read_text(encoding="utf-8").replace("hello_world", name), encoding="utf-8")
    title = name.replace("_", " ").capitalize()
    surface = "python" if template == "python" else "native_sdk"
    modules = "".join(f'    {{ name = "{library}", surfaces = ["{surface}"] }},\n' for library in libraries)
    manifest = target / "isaacsim.toml"
    text = manifest.read_text(encoding="utf-8")
    for key, value in (
        ("id", f'"{name}"'),
        ("title", f'"{title}"'),
        ("summary", f'"Starting point that uses {", ".join(libraries)}."'),
        ("owners", f'["{name}"]'),
    ):
        text = re.sub(rf"(?m)^{key} = .*$", f"{key} = {value}", text)
    manifest.write_text(re.sub(r"(?ms)^modules = \[.*?^\]", f"modules = [\n{modules}]", text), encoding="utf-8")
    (target / "README.md").write_text(
        f"# {title}\n\nRun from the workspace that contains this project:\n\n"
        f"```bash\nisaacsim-cli run {name}\n```\n\n"
        "`isaacsim-cli` installs the pinned library wheels on first run. Run the project only through `isaacsim-cli`: "
        "a stray `__pycache__` directory under `source/examples` makes every `isaacsim-cli` command in this workspace "
        "fail.\n\n"
        "`isaacsim.toml` lists the chosen libraries; `isaacsim-cli` adds the rest. Edit that list to change the "
        "selection.\n",
        encoding="utf-8",
    )


async def _publish(
    backend: WheelBackend, name: str, populate: Callable[[Path], str], emit: Callable[[str], None]
) -> Path:
    """Write a project directory under the workspace lock and validate it with the example runner.

    Args:
        backend: Opened workspace backend.
        name: Project name; it becomes the example ID and directory name.
        populate: Fills the new directory and returns the action (`run` or `build`) to validate.
        emit: Callback receiving literal output chunks.

    Returns:
        The project directory; it is removed again if the runner rejects it.

    Raises:
        BackendError: The project directory already exists.
    """
    release, workspace = backend.release, backend.workspace_path
    validate_name(name, release_ids(release))
    with backend.operation():
        target = backend.root / PROJECTS / name
        if target.exists() or target.is_symlink():
            raise BackendError(f"Preserving existing project: {target}")
        requirements = backend.root / SYSTEM_REQUIREMENTS
        if not requirements.is_file():
            emit("Fetching shared system requirements\n")
            with staging_directory(".isaacsim-common-", workspace) as temporary:
                checkout = Path(temporary) / "checkout"
                repository = load_workspace(workspace)["repository"]
                await fetch_git(repository, release["source_revision"], checkout, emit, paths=[SYSTEM_REQUIREMENTS])
                requirements.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(checkout / SYSTEM_REQUIREMENTS, requirements)
        try:
            await backend.validate_action(populate(target), name)
        except BaseException:
            shutil.rmtree(target, ignore_errors=True)
            raise
    return target


async def create_project(
    workspace: Path,
    name: str,
    template: str,
    selection: Iterable[str],
    emit: Callable[[str], None] = lambda text: None,
) -> tuple[Path, Resolution]:
    """Write a project into an existing workspace and validate it with the example runner.

    Args:
        workspace: Workspace directory containing workspace.json.
        name: Project name; it becomes the example ID and directory name.
        template: Project template, one of `TEMPLATES`.
        selection: Library IDs to depend on.
        emit: Callback receiving literal output chunks.

    Returns:
        The project directory and the resolved selection.

    Raises:
        BackendError: The workspace is standalone, the name, template, or library selection is invalid, the project
            already exists, or the example runner rejects the project.
    """
    backend = WheelBackend.from_workspace(workspace)
    if backend.standalone:
        raise BackendError("Cannot create projects in a standalone example workspace.")
    result = resolve(selection, backend.release["packages"])
    errors = [*result.errors, *template_errors(template, result.explicit, backend.release)]
    if errors:
        raise BackendError("\n".join(errors))
    libraries = list(dict.fromkeys(("isaacsim_common", *result.explicit)))

    def populate(target: Path) -> str:
        _write_template(target, name, template, libraries)
        return "run" if template == "python" else "build"

    return await _publish(backend, name, populate, emit), result


async def duplicate_project(
    workspace: Path,
    source_path: str,
    name: str,
    emit: Callable[[str], None] = lambda text: None,
) -> Path:
    """Copy an example into the workspace as a new project with its own ID.

    Args:
        workspace: Workspace directory containing workspace.json.
        source_path: `Example.path` of the example to copy; its sources must be downloaded.
        name: New project name; it becomes the example ID and directory name.
        emit: Callback receiving literal output chunks.

    Returns:
        The new project directory.

    Raises:
        BackendError: The workspace is standalone or the example sources are not downloaded.
    """
    backend = WheelBackend.from_workspace(workspace)
    if backend.standalone:
        raise BackendError("Cannot duplicate examples in a standalone example workspace.")
    source = backend.root / "source/examples" / source_path
    if not (source / "isaacsim.toml").is_file():
        raise BackendError(f"The sources for {source_path} are not downloaded.")

    def populate(target: Path) -> str:
        shutil.copytree(
            source,
            target,
            ignore=shutil.ignore_patterns(
                "*_cache",
                *GENERATED_DIRECTORY_NAMES,
                *GENERATED_FILE_NAMES,
                *(f"*{suffix}" for suffix in GENERATED_FILE_SUFFIXES),
            ),
        )
        path = target / "isaacsim.toml"
        text = re.sub(r"(?m)^id\s*=.*$", f'id = "{name}"', path.read_text(encoding="utf-8"), count=1)
        text = re.sub(r'(?m)^title\s*=\s*"(.*)"\s*$', lambda match: f'title = "{match[1]} (copy)"', text, count=1)
        path.write_text(text, encoding="utf-8")
        return "run" if re.search(r"(?m)^\[run\]", text) else "build"

    return await _publish(backend, name, populate, emit)


def editor_command(path: Path) -> tuple[list[str], bool] | None:
    """Pick how to open a directory in an editor.

    Args:
        path: Directory to open.

    Returns:
        The command and whether the caller must wait for it (a terminal editor owns the screen),
        or None when no editor is available.
    """
    if editor := os.environ.get("VISUAL") or os.environ.get("EDITOR"):
        # POSIX splitting would treat the backslashes in Windows paths as escapes.
        windows = sys.platform == "win32"
        argv = shlex.split(editor, posix=not windows)
        if windows:
            argv = [part[1:-1] if len(part) > 1 and part[0] == part[-1] == '"' else part for part in argv]
        return ([*argv, str(path)], True) if shutil.which(argv[0]) else None
    opener = shutil.which("code") or shutil.which({"darwin": "open", "win32": "explorer"}.get(sys.platform, "xdg-open"))
    return ([opener, str(path)], False) if opener else None
